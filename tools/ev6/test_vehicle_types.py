"""Offline tests for the kinds of vehicles on the phone's vision page. No net, no camera."""
import hashlib
import io
import json
import math
import sys
import tempfile
import time
import unittest
import zipfile
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

from openpilot.system.mapweb import vehicle_types as vt

DAY = 1141.5  # pixels, focal length


def box(kind, d, lat, width, confidence=0.8):
  away = d + vt.CAMERA_BACK
  return [kind, confidence, *(math.degrees(math.atan2(-lat + s * width / 2, away)) for s in (-1, 1)), away]


class TestKinds(unittest.TestCase):
  def drive(self, kinds, vehicles, start, seconds, boxes=(), delay=1.2):
    """20 updates a second, one picture a second whose answer comes late"""
    waiting, out = [], None
    for i in range(round(seconds * 20)):
      t = start + i / 20
      out = kinds.update(vehicles(t), t)
      if i % 20 == 0:
        waiting.append((t, boxes(t) if callable(boxes) else list(boxes)))
      while waiting and waiting[0][0] + delay <= t:
        kinds.result(*waiting.pop(0))
    return out

  def test_one_picture_is_not_enough(self):
    kinds = vt.Kinds()
    kinds.update([(20, 0)], 1.0)
    kinds.result(1.0, [box("large", 20, 0, 2.5, 0.99)])
    self.assertEqual(kinds.update([(20, 0)], 1.05), [None])

  def test_one_clear_picture_is_enough_for_a_scooter(self):
    for confidence, kind in ((0.7, "scooter"), (0.3, None)):
      kinds = vt.Kinds()
      kinds.update([(20, 0), (30, 3)], 1.0)
      self.assertEqual([x[1:] for x in kinds.unknown()], [[0.0, 21.5, 0], [-5.4, 31.7, 0]])
      kinds.result(1.0, [box("scooter", 20, 0, 0.8, confidence)])
      self.assertEqual((kinds.update([(20, 0), (30, 3), (-9, 3)], 1.05), len(kinds.unknown())), ([kind, None, None], 1 if kind else 2))

  def test_kinds_and_a_late_answer(self):
    # an oncoming bus passes a scooter while the picture is looked at
    def vehicles(t):
      return [(20, -1.0), (80 - 12 * t, 3.5)]

    def boxes(t):
      return [box("scooter", 20, -1.0, 0.8), box("large", 80 - 12 * t, 3.5, 2.5)]
    self.assertEqual(self.drive(vt.Kinds(), vehicles, 0.0, 5.0, boxes), ["scooter", "large"])

  def test_remembered_beside_and_behind_us(self):
    kinds = vt.Kinds()
    self.drive(kinds, lambda t: [(20, 3.0)], 0.0, 5.0, [box("scooter", 20, 3.0, 0.8)])
    self.assertEqual(self.drive(kinds, lambda t: [(20 - 10 * (t - 5), 3.0)], 5.0, 5.0), ["scooter"])
    self.assertEqual(kinds.update([], 10.0), [])
    self.assertEqual(kinds.update([(-40, 3.0)], 11.0), ["scooter"])  # the radar lost it for a second
    self.assertEqual(kinds.update([(-40, 3.0)], 13.0), [None])       # too long, may be another one

  def test_another_radar_takes_over_beside_us(self):
    for start, end, kept in ((3.0, -3.0, ["scooter"]), (43.0, 37.0, [None])):  # further away it is another vehicle
      kinds = vt.Kinds()
      self.drive(kinds, lambda t, at=start: [(at + 5 - t, 3.0)], 0.0, 5.0, lambda t, at=start: [box("scooter", at + 5 - t, 3.0, 0.8)])
      self.assertEqual(kinds.update([(start, 3.0)], 5.0), ["scooter"])
      self.assertEqual(kinds.update([(end, 3.4)], 5.05), kept)
    kinds = vt.Kinds()
    self.drive(kinds, lambda t: [(8 - t, 3.0)], 0.0, 5.0, lambda t: [box("scooter", 8 - t, 3.0, 0.8)])
    self.assertEqual(kinds.update([(-3.0, 3.4), (2.9, 3.0)], 5.05), [None, "scooter"])  # still there itself

  def test_a_scooter_beside_a_car(self):
    """At first only the box of the car behind it is there"""
    kinds, start = vt.Kinds(), 0.0
    self.assertEqual(self.drive(kinds, lambda t: [(20, 0)], start, 5.0, [box("car", 22, 0.3, 1.8)]), ["car"])
    self.assertEqual([x[3] for x in kinds.unknown()], [1])  # it is looked at again
    self.assertEqual(self.drive(kinds, lambda t: [(20, 0)], 5.0, 5.0, [box("car", 22, 0.3, 1.8), box("scooter", 20, 0, 0.8, 0.6)]), ["scooter"])

  def test_the_lead_of_the_model_is_somewhere_else(self):
    """openpilot's model has the lead 0.3 m left of the middle, the scooter is 2 m left. A target of the radar is not taken for it"""
    for vehicle, kind in (((14, 0.3, "lead"), "scooter"), ((14, 0.3, "front"), None)):
      kinds = vt.Kinds()
      kinds.update([vehicle], 1.0)
      kinds.result(1.0, [box("scooter", 12, 2.0, 0.8)])
      self.assertEqual(kinds.now(), [kind])
    kinds.update([(14, 0.3, "lead"), (14, 1.9, "front")], 2.0)
    kinds.result(2.0, [box("scooter", 12, 2.0, 0.8)])
    self.assertEqual(kinds.now()[1], "scooter")  # it goes to the one that fits best

  def test_the_picture_sees_it_before_the_radar(self):
    for later, kind in ((1.0, "scooter"), (2.5, None)):
      kinds = vt.Kinds()
      kinds.update([], 1.0)
      kinds.result(1.0, [box("scooter", 15, 3.0, 0.8), box("car", 15, -3.0, 1.8)])
      self.assertEqual(kinds.update([(17, 3.2), (15, -3.0)], 1.0 + later), [kind, None])

  def test_a_mistake_now_and_then(self):
    kinds, turn = vt.Kinds(), iter(range(100))
    out = self.drive(kinds, lambda t: [(22, 0)], 0.0, 30.0, lambda t: [box("large" if next(turn) % 4 == 3 else "car", 22, 0, 1.8, 0.6)])
    self.assertEqual(out, ["car"])

  def test_a_box_of_something_else(self):
    for wrong in (box("large", 60, 0, 2.5), box("scooter", 20, 0, 3.0), box("car", 20, 6, 1.8)):  # far behind it, too wide, beside it
      self.assertEqual(self.drive(vt.Kinds(), lambda t: [(20, 0)], 0.0, 6.0, [wrong]), [None])

  def test_clock_and_order(self):
    kinds = vt.Kinds()
    kinds.result(1.0, [box("car", 20, 0, 1.8)])
    kinds.update([(20, 0)], 5.0)
    kinds.result(1.0, [box("car", 20, 0, 1.8)])  # nobody knows any more where they were
    self.assertEqual(kinds.targets[0].scores, {})
    self.assertEqual(kinds.update([(20, 0)], 2.0), [None])


class TestPicture(unittest.TestCase):
  def test_road_geometry(self):
    # 1.8 m wide, 20 m ahead and 1 m left, camera turned 3 degrees and tilted 2
    pitch, yaw, up = math.radians(-2), math.radians(-3), 1.25
    x = [672 + DAY * math.tan(math.atan2(a, 20) + yaw) for a in (-1.9, -0.1)]
    y = 380 + DAY * (-math.tan(pitch) + up / 20)
    (kind, _, left, right, ground), = vt.to_road([["car", 0.9, x[0], y - 80, x[1], y]], (0, 0, 1344, 760), 1344, 760, DAY, pitch, yaw, up)
    self.assertEqual(kind, "car")
    self.assertAlmostEqual(2 * 20 * math.tan(math.radians(right - left) / 2), 1.8, delta=0.03)
    self.assertAlmostEqual((left + right) / 2, math.degrees(math.atan2(-1.0, 20)), delta=0.05)
    self.assertAlmostEqual(ground, 20, delta=0.1)

  def test_edges_of_the_view(self):
    view = (336, 100, 672, 600)
    self.assertEqual(vt.to_road([["car", 0.9, 337, 300, 500, 500]], view, 1344, 760, DAY, 0, 0), [])
    self.assertIsNone(vt.to_road([["car", 0.9, 400, 300, 700, 699]], view, 1344, 760, DAY, 0, 0)[0][4])

  def test_colours_and_place(self):
    luma, chroma = np.full((760, 1344), 80, np.uint8), np.full((380, 672, 2), 128, np.uint8)
    luma[400:500, 600:700], chroma[200:250, 300:350] = 76, (85, 255)  # red
    for view in ((0, 0, 1344, 760), (450, 250, 400, 400), (300, 0, 760, 760)):
      data, scale = vt.picture(luma, chroma, view)
      self.assertEqual((data.shape, data.dtype), ((1, 3, vt.SIZE, vt.SIZE), np.float32))
      x, y = round((650 - view[0]) * scale), round((450 - view[1]) * scale)
      blue, green, red = data[0, :, y, x]
      self.assertTrue(red > 150 and blue == green == 0, data[0, :, y, x])
      self.assertEqual(len(set(data[0, :, 5, 5])), 1)  # grey

  def test_more_contrast(self):
    luma, chroma = np.tile(np.linspace(60, 120, 1344), (760, 1)).astype(np.uint8), np.full((380, 672, 2), 128, np.uint8)
    data, _ = vt.picture(luma, chroma, (0, 0, 1344, 760))
    seen = data[0, 0, :230]
    self.assertTrue(seen.min() < 5 and 220 < seen.max() <= 255)

  def test_where_it_looks(self):
    aim, camera = vt.Aim(), (1344, 760, DAY, math.radians(-2), math.radians(-3), 1.25)
    aim.EVERY = 100  # the whole picture in between has its own test
    targets = [[1, 5.0, 41.5, 0], [2, -2.0, 25.0, 0], [3, 60.0, 9.0, 0], [4, -4.0, 6.0, 0]]
    views = [aim(targets, *camera) for _ in range(4)]
    self.assertEqual([v[0] == (0, 0, 1344, 760) for v in views[:3]], [True, False, False])  # near ones fill the picture, 3 is out of it
    for (view, wait), (_, angle, away, _) in zip(views[1:3], (targets[1], targets[0]), strict=True):
      x, y = 672 + DAY * math.tan(math.radians(angle - 3)), 380 + DAY * (math.tan(math.radians(2)) + 1.25 / away)
      self.assertTrue(view[0] + 60 < x < view[0] + view[2] - 60 and view[1] < y - 0.8 * DAY * 1.7 / away and y < view[1] + view[3] - 20)
      self.assertEqual(wait, 0)
    aim.looks[2] = 0
    self.assertTrue(aim.wanted(targets))
    for _ in range(20):
      aim(targets, *camera)
    self.assertFalse(aim.wanted(targets))  # all were looked at enough
    more = [aim(targets, *camera) for _ in range(6)]  # now and then all the same, in turn with the whole picture
    self.assertEqual({wait for _, wait in more}, {vt.IDLE})
    self.assertEqual([v == (0, 0, 1344, 760) for v, _ in more[::2]], [True] * 3)
    self.assertFalse(all(v == (0, 0, 1344, 760) for v, _ in more[1::2]) or aim.wanted(targets))
    self.assertTrue(aim.wanted([*targets, [5, 0.0, 30.0, 0]]))
    self.assertEqual(aim([], *camera), ((0, 0, 1344, 760), vt.IDLE))

  def test_several_in_one_picture(self):
    aim, camera = vt.Aim(), (1344, 760, DAY, 0.0, 0.0, 1.25)
    (x, _, side, _), _ = aim([[1, -3.0, 20.0, 0], [2, 6.0, 22.0, 0], [3, 25.0, 21.0, 0]], *camera)
    self.assertEqual(aim.looks, {1: 1, 2: 1, 3: 0})
    for angle in (-3.0, 6.0):
      self.assertTrue(x + 40 < 672 + DAY * math.tan(math.radians(angle)) < x + side - 40)

  def test_the_whole_picture_in_between(self):
    aim, camera = vt.Aim(), (1344, 760, DAY, 0.0, 0.0, 1.25)
    whole = [aim([[i, 0.0, 30.0, 0]], *camera)[0] == (0, 0, 1344, 760) for i in range(9)]  # always a new one to find out about
    self.assertEqual(whole, [False, False, True] * 3)

  def test_each_net_gets_its_own_picture(self):
    def session(shapes, rows):
      def run(_, given):
        (data,), out = given.values(), np.zeros((1, rows, 85), np.float32)
        shapes.append(data.shape)
        out[0, 0, 4], out[0, 0, 5 + 3] = 1.0, 0.4  # a scooter it is not sure of
        return [out]
      return Obj(run=run, get_inputs=lambda: [Obj(name="images")])
    net, near, whole = vt.Net.__new__(vt.Net), [], []
    net.session, net.whole, net.name = session(near, 3549), session(whole, 2184), "images"
    luma, chroma = np.full((760, 1344), 80, np.uint8), np.full((380, 672, 2), 128, np.uint8)
    self.assertEqual(len(net.look(luma, chroma, (400, 200, 400, 400))[0]), 1)
    found, data, scale = net.look(luma, chroma, (0, 0, 1344, 760))
    self.assertEqual((found, near, whole), ([], [(1, 3, 416, 416)], [(1, 3, 256, 416)]))
    self.assertEqual(data[0, 0, 100, 100], 80)  # as it was trained: without more contrast
    self.assertEqual(vt.draw(data, [["car", 0.8, 0, 0, 1344, 760]], [[1, 0.0, 20.0, 0]], (0, 0, 1344, 760), scale, (1344, 760, DAY, 0, 0, 1.2))[:4], b"\x89PNG")
    net.whole = None  # not loaded yet
    net.look(luma, chroma, (0, 0, 1344, 760))
    self.assertEqual(near[-1], (1, 3, 416, 416))

  def test_riders(self):
    person, scooter = ["person", 0.8, 100, 100, 140, 180], ["scooter", 0.4, 105, 140, 135, 200]
    (kind, confidence, *place), = vt.riders([person, scooter])
    self.assertEqual((kind, place), ("scooter", [100, 100, 140, 200]))
    self.assertAlmostEqual(confidence, 1 - 0.6 * 0.52)
    (kind, confidence, *_), = vt.riders([person])  # the net did not see the scooter
    self.assertEqual((kind, round(confidence, 2)), ("scooter", 0.48))
    car = ["car", 0.9, 80, 90, 260, 190]
    self.assertEqual(vt.riders([person, car]), [car])  # the driver, or somebody beside it

  def test_picture_to_look_at(self):
    data = np.full((1, 3, vt.SIZE, vt.SIZE), 90, np.float32)
    camera = (1344, 760, DAY, 0.0, 0.0, 1.22)
    png = vt.draw(data, [["scooter", 0.8, 500, 300, 560, 420]], [[1, 0.0, 20.0, 0], [2, 89.0, 5.0, 0]], (400, 200, 400, 400), 1.04, camera)
    self.assertEqual((png[:8], png[-8:-4]), (b"\x89PNG\r\n\x1a\n", b"IEND"))
    from PIL import Image
    seen = np.asarray(Image.open(io.BytesIO(png)))
    self.assertEqual((seen.shape, tuple(seen[150, 104]), tuple(seen[5, 5])), ((vt.SIZE, vt.SIZE, 3), (40, 230, 90), (90, 90, 90)))

  def test_decode_one_box_for_one_thing(self):
    out = np.full((3549, 85), -9.0, np.float32)
    out[:, 4:] = 0
    first = 52 * 52 + 26 * 26  # the coarse grid, 32 pixels
    for i, (kind, score) in enumerate(((2, 0.9), (7, 0.6))):
      row = first + 5 * 13 + 6 + i
      out[row, :4] = (0.5 - i, 0.5, math.log(3), math.log(2))
      out[row, 4], out[row, 5 + kind] = 1.0, score
    out[0, :4], out[0, 4], out[0, 5 + 9] = 0, 1.0, 0.9  # a traffic light
    found = vt.decode(out, (0, 0, 1344, 760), 0.5)
    self.assertEqual([f[0] for f in found], ["car"])
    self.assertTrue(np.allclose(found[0][2:], (320, 288, 512, 416)))


class TestLoading(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.folder = Path(folder.name)

  def test_only_the_right_file(self):
    source = self.folder / "source"
    source.write_bytes(b"net" * 1000)
    good = (source.as_uri(), 3000, hashlib.sha256(b"net" * 1000).hexdigest())
    for entry in (good[:2] + ("0" * 64,), (good[0], 2999, good[2]), (good[0], 3001, good[2])):
      with mock.patch.dict(vt.FILES, {"net": entry}), self.assertRaises(OSError):
        vt.fetch(self.folder, "net", lambda have: None, lambda: True)
      self.assertFalse((self.folder / "net").exists())
    with mock.patch.dict(vt.FILES, {"net": good}):
      with self.assertRaises(OSError):
        vt.fetch(self.folder, "net", lambda have: None, lambda: False)  # the car was started
      vt.fetch(self.folder, "net", lambda have: None, lambda: True)
    self.assertEqual((self.folder / "net").read_bytes(), b"net" * 1000)

  def test_unpack_takes_what_runs(self):
    with zipfile.ZipFile(self.folder / (vt.RUNTIME + ".whl"), "w") as z:
      for name in ("onnxruntime/__init__.py", "onnxruntime/capi/a.so", "onnxruntime/tools/b.py", "../evil"):
        z.writestr(name, "x")
    vt.unpack(self.folder)
    found = {str(p.relative_to(self.folder)) for p in self.folder.rglob("*") if p.is_file()}
    self.assertEqual(found, {f"{vt.RUNTIME}/{n}" for n in ("complete", "onnxruntime/__init__.py", "onnxruntime/capi/a.so")})

  def test_only_the_net_is_new(self):
    """The C4 has the runtime from before, without its wheel"""
    source, runtime = self.folder / "source", self.folder / vt.RUNTIME
    source.write_bytes(b"net")
    runtime.mkdir()
    (runtime / "complete").touch()
    (self.folder / vt.OLD).touch()
    good = source.as_uri(), 3, hashlib.sha256(b"net").hexdigest()
    with mock.patch.dict(vt.FILES, {vt.NET: good, vt.WHOLE: good}), \
         mock.patch.object(vt.platform, "machine", return_value="aarch64"), mock.patch.object(vt.sys, "version_info", (3, 12)):
      self.assertFalse(vt.ready(self.folder))
      vt.load(folder=self.folder)
      self.assertTrue(vt.ready(self.folder) and vt.complete(self.folder))
      (self.folder / vt.WHOLE).unlink()  # a C4 from before the net for the whole picture goes on with the other one
      self.assertTrue(vt.ready(self.folder) and not vt.complete(self.folder))
      vt.load(folder=self.folder)
      self.assertTrue(vt.complete(self.folder))
    self.assertFalse((self.folder / vt.OLD).exists())

  def test_wrong_machine(self):
    with mock.patch.object(vt.platform, "machine", return_value="x86_64"), self.assertRaises(OSError):
      vt.load(folder=self.folder)


CHILD = "import sys,json,time;print(json.dumps(dict(t=1.0,ms=300,boxes=[])),flush=True);sys.stdin.read()"


class TestRecogniser(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.watched, self.driving, self.there = False, True, True
    for name, value in (("SWITCH", Path(folder.name) / "on"), ("ready", lambda folder=None: self.there), ("complete", lambda folder=None: self.there)):
      patcher = mock.patch.object(vt, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    with mock.patch.object(vt.threading, "Thread"):  # the steps are taken by hand
      self.r = vt.Recogniser(lambda: self.watched, lambda: self.driving, lambda: True, command=[sys.executable, "-c", CHILD])
    self.addCleanup(lambda: self.r.process and self.r.close())

  def test_runs_only_while_somebody_looks(self):
    self.watched = True
    self.r.step(100)
    self.assertIsNone(self.r.process)  # off
    self.r.switch(True)
    self.r.step(101)
    deadline = time.monotonic() + 5
    while not self.r.results and time.monotonic() < deadline:
      time.sleep(0.02)
    self.assertEqual((list(self.r.results), self.r.status), ([(1.0, [])], "辨識中，每張 0.3 秒"))
    child, self.watched = self.r.process, False
    self.r.step(110)
    self.assertIs(self.r.process, child)  # the phone may come back
    self.r.step(130)
    self.assertEqual((self.r.process, child.returncode), (None, 0))
    self.watched = True
    self.r.step(131)
    child = self.r.process
    self.r.switch(False)
    self.r.step(132)
    self.assertEqual((self.r.process, child.returncode, self.r.show()), (None, 0, {"on": False, "status": ""}))

  def test_tells_where_to_look_and_never_waits(self):
    self.r.command, self.watched = [sys.executable, "-c", "import sys,json;x=json.loads(sys.stdin.readline())['targets'];" +
                                    "print(json.dumps(dict(t=2.0,ms=600,every=1.5,boxes=x)),flush=True);import time;time.sleep(60)"], True
    self.r.switch(True)
    self.r.tell([[1, 0.0, 20.0]], 99)  # not running yet
    self.r.step(100)
    self.r.tell([[1, 0.0, 20.0]], 100)
    deadline = time.monotonic() + 5
    while not self.r.results and time.monotonic() < deadline:
      time.sleep(0.02)
    self.assertEqual((list(self.r.results), self.r.status), ([(2.0, [[1, 0.0, 20.0]])], "辨識中，每張 0.6 秒，每 1.5 秒看一次"))
    start = time.monotonic()
    for i in range(1000):  # it does not read any more
      self.r.tell([[1, 0.0, 20.0]] * 20, 101 + i)
    self.assertLess(time.monotonic() - start, 1)
    self.r.process.kill()

  def test_gives_up_until_the_next_drive(self):
    self.r.command, self.watched = [sys.executable, "-c", "raise SystemExit(1)"], True
    self.r.switch(True)
    for i in range(20):
      self.r.step(100 + i)
      if self.r.process:
        self.r.process.wait(5)
    self.assertEqual((self.r.started, self.r.status), (self.r.TRIES, "辨識程式開不起來"))
    self.driving = False
    self.r.step(130)
    self.assertEqual(self.r.started, 0)

  def test_loads_only_with_the_car_off(self):
    self.there = False
    self.r.switch(True)
    with mock.patch.object(vt, "load") as load:
      self.r.step(100)
      load.assert_not_called()
      self.assertIn("等待熄火", self.r.status)
      self.driving = False
      self.r.step(101)
      load.assert_called_once()
    self.assertEqual(json.loads(json.dumps(self.r.show()))["on"], True)


if __name__ == "__main__":
  unittest.main()
