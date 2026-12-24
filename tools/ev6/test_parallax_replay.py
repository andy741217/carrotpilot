"""Offline tests for the replay of recorded drives: a made-up drive to a junction, with real video files when ffmpeg can write them."""
import contextlib
import io
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import parallax_replay as replay
import test_parallax as made_up

from openpilot.cereal import log
from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.parallax.vision.taps import WIDTH

FPS, SPEED, SECONDS = 20, 8.0, 20
W, H = 1344, 760


def write_drive(folder, turn=0):
  """20 s to the north at 8 m/s, over the junction (100 m to the north) after 14 s; then on or to the side"""
  data = b""

  def add(t, kind, fill):
    nonlocal data
    e = log.Event.new_message(logMonoTime=int(t * 1e9), valid=True)
    fill(e.init(kind))
    data += e.to_bytes()

  def spot(t):
    s = SPEED * t - 12
    return (0, s) if s < 100 or not turn else (turn * (s - 100), 100)

  def gps(m, t):
    m.longitude, m.latitude = map(float, made_up.meters(*spot(t - 0.22)))
    m.hasFix, m.horizontalAccuracy, m.speed, m.bearingDeg = True, 2.0, SPEED, 0.0

  for i in range(SECONDS * FPS):
    t = 100 + i / FPS
    add(t, "carState", lambda m: setattr(m, "vEgo", SPEED))
    add(t, "controlsState", lambda m: setattr(m, "curvature", 0.0))
    add(t, "extrinsicsCalibration", lambda m: setattr(m, "rpyCalib", [0.0, 0.0, 0.0]))
    add(t, "deviceState", lambda m: setattr(m, "deviceType", "mici"))
    add(t, "narrowRoadCameraState", lambda m: setattr(m, "sensor", "os04c10"))
    for kind in ("narrowRoadEncodeIdx", "wideRoadEncodeIdx"):
      def index(m, i=i, t=t):
        m.frameId, m.segmentId, m.timestampEof = 1000 + i, i, int(t * 1e9)
      add(t + 0.01, kind, index)
    if i % 4 == 0:
      add(t, "gpsLocation", lambda m, t=t: gps(m, t - 100))
  add(105, "clocks", lambda m: setattr(m, "wallTimeNanos", int(1.7982e18)))
  (folder / "rlog").write_bytes(data)


def video(path, brightness):
  frame = b"".join(np.full(n, v, np.uint8).tobytes() for n, v in ((W * H, brightness), (W * H // 4, 100), (W * H // 4, 150)))
  frames = [frame[:W * H // 2] + bytes([40 + i % 150]) * (W * H // 2) + frame[W * H:] for i in range(SECONDS * FPS)]
  p = subprocess.Popen(["ffmpeg", "-v", "error", "-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", f"{W}x{H}", "-r", "20", "-i", "pipe:0", "-c:v", "libx265",
                        "-preset", "ultrafast", "-x265-params", "log-level=none", "-f", "hevc", str(path)], stdin=subprocess.PIPE)
  for f in frames:
    p.stdin.write(f)
  p.stdin.close()
  return p.wait() == 0


class Model:
  """Big without a Chestnut: looks at the pictures it gets"""
  def __init__(self, *args):
    self.inner = made_up.state()
    self.parallax_runner, self.state_pairs, self.seen = self.inner.parallax_runner, {}, []

  def warmup(self):
    pass

  def reset_parallax(self):
    self.parallax_runner.reset()

  def run(self, bufs, transforms, inputs, after):
    img = bufs["img"]
    self.seen.append((int(img.data[0]), int(img.data[img.stride * (H - 10)]), len(img.data)))
    after()
    out = self.inner._decode_output(np.zeros(WIDTH, np.float32))
    self.parallax_row = self.inner.parallax_row
    return out


class TestReplay(unittest.TestCase):
  def drive(self, folder, turn=0):
    write_drive(folder, turn)
    drive = replay.Drive()
    drive.add(folder / "rlog")
    drive.finish()
    return drive

  def test_finds_the_junction_and_what_the_driver_did(self):
    renderer, model_map = made_up.crossing(), made_up.ModelMap(made_up.v4.weights())
    for turn, word in ((0, "直走"), (-1, "左轉"), (1, "右轉")):
      with tempfile.TemporaryDirectory() as folder:
        drive = self.drive(Path(folder), turn)
      self.assertEqual((len(drive.frames), len(drive.fixes)), (SECONDS * FPS, SECONDS * FPS // 4))
      found = replay.junctions(drive, lambda place: model_map.roads_around(place, renderer.archive, renderer.zoom), replay.local_meters)
      self.assertEqual(len(found), 1)
      self.assertAlmostEqual(found[0][0], 114, delta=0.4)
      self.assertEqual(replay.bend(found[0][5]), word)

  def test_route_lines(self):
    way, crossing = np.array([0., 1.]), np.array([-1., 0.])  # to the north, the road goes to the west
    for kind, end in (("left", (-400, 0)), ("right", (400, 0)), ("straight", (0, 400))):
      line, changes = replay.route_line(kind, np.zeros(2), way, crossing)
      np.testing.assert_allclose(line[-1], end, atol=1e-9)
      self.assertEqual([c[2] for c in changes], {"left": [-1], "right": [1], "straight": []}[kind])

  def test_the_whole_report(self):
    with tempfile.TemporaryDirectory() as root:
      folder = Path(root)
      drive = self.drive(folder)
      if not (video(folder / "fcamera.hevc", 90) and video(folder / "ecamera.hevc", 60)):
        self.skipTest("no HEVC encoder")
      model, text = Model(), io.StringIO()
      renderer = made_up.crossing()
      renderer.archive.prefetch = lambda tiles: None
      amd = mock.MagicMock()
      with contextlib.redirect_stdout(text), mock.patch.object(modeld, "ModelState", lambda *args: model), \
          mock.patch("openpilot.selfdrive.navigation.renderer.MapRenderer", lambda archive: renderer), \
          mock.patch("openpilot.selfdrive.navigation.tiles.open_archive", lambda: None), mock.patch.dict(sys.modules, {"tinygrad.runtime.ops_amd": amd}):
        replay.report(Obj(at=None, junctions=6), drive, "ffmpeg")
    out = text.getvalue()
    for part in ("路口 1", "你當時：直走", "40公尺前", "25公尺前", "12公尺前", "沒給路線→", "照路線走："):
      self.assertIn(part, out)
    self.assertNotIn(str(made_up.HOME[0]), out)
    first, half, _ = zip(*model.seen, strict=True)
    self.assertLess(max(abs(np.array(first) - 90)), 4)  # brightness as recorded
    steps = np.diff(half)
    self.assertTrue(np.isin(steps[np.abs(steps) < 20], (0, 1, 2)).all())  # every frame once, in order


if __name__ == "__main__":
  unittest.main()
