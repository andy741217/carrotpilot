"""What a lane change would meet and what we cannot know, see overtake_shadow.py"""
import math
import pathlib
import re
import unittest
from types import SimpleNamespace as Obj

from openpilot.system.mapweb import overtake_shadow as S

ROOT = pathlib.Path(__file__).parents[2]
V = 100 / 3.6


def car(number, x, y, v, sources=2, sure=True, left=0.0, accel=0.0, kind=2, length=4.6):
  return Obj(number=number, x=x, y=y, ahead=v, left=left, accel=accel, length=length, kind=kind, sources=sources, sure=sure)


def at(row, x):
  return row[int((x - S.BACK) // S.CELL)]


def look(cars, seconds=1.4, shadow=None, t=10.0, v=V, **k):
  """Drives on for some time. cars: as they are at the end"""
  shadow = shadow or S.Shadow()
  n = round(seconds / 0.2)
  for i in range(n + 1):
    back = (n - i) * 0.2
    now = [Obj(**(vars(c) | {"x": c.x - (c.ahead - v) * back})) for c in cars]
    out = shadow.step(t + i * 0.2, v, 0.0, now, k.get("front", True), k.get("corner", True), lead=k.get("lead", (40.0, 80 / 3.6)), set_speed=110 / 3.6,
                      signal=k.get("signal", False), line=k.get("line"), age=k.get("age", 0.05))
  return out


class TestOvertakeShadow(unittest.TestCase):
  def test_the_example_of_the_readme(self):
    """C: 60 m behind us in the left lane, 140 to our 100 km/h"""
    out = look([car(3, -60.0 - 4.68 - 2.3, 3.5, 140 / 3.6), car(1, 45.0, 3.5, 105 / 3.6), car(2, 40.0, 0.0, 80 / 3.6)])
    number, gap, faster, arrives, ahead = out["who"]
    self.assertEqual((number, ahead), (3, False))
    self.assertAlmostEqual(gap, 60.0, delta=0.1)
    self.assertAlmostEqual(faster * 3.6, 40.0, delta=0.1)
    self.assertAlmostEqual(arrives, 5.4, delta=0.05)
    self.assertIn(out["verdict"], (S.CONFLICT, S.CLOSE))
    self.assertTrue(out["wanted"])
    self.assertEqual(out["rule"], "car behind")  # what drives sees it too
    self.assertGreater(out["later"], 2)  # once it is past

  def test_nobody_reported_is_not_free(self):
    out = look([])
    left = out["view"][S.LEFT]
    self.assertEqual((at(left, -50.0), at(left, -98.0)), (S.FREE, S.UNKNOWN))  # beyond what the radars have been seen to reach
    self.assertEqual(at(out["view"][2], -2.0), S.UNKNOWN)  # nobody has driven there yet, to our right
    self.assertEqual(out["verdict"], S.CLEAR)
    blind = look([], corner=False)
    self.assertEqual((set(blind["view"][S.LEFT][:20]), blind["verdict"], blind["blind"], blind["rule"]), ({S.UNKNOWN}, S.BLIND, ["radar"], "no radar"))

  def test_the_radars_have_just_begun(self):
    self.assertEqual(look([], seconds=0.6)["verdict"], S.BLIND)

  def test_old_reports_count_for_nothing(self):
    out = look([car(3, -30.0, 3.5, V)], age=0.5)
    self.assertEqual((out["verdict"], out["cars"]), (S.BLIND, []))
    self.assertNotIn(S.FREE, [s for row in out["view"] for s in row])

  def test_who_is_lost_is_not_gone(self):
    shadow = S.Shadow()
    look([car(3, -30.0, 3.5, V)], shadow=shadow)
    out = look([], seconds=0.4, shadow=shadow, t=11.6)
    self.assertEqual(at(out["view"][S.LEFT], -30.0), S.UNKNOWN)
    self.assertEqual(out["verdict"], S.BLIND)
    self.assertEqual(at(look([], seconds=6.5, shadow=shadow, t=12.2)["view"][S.LEFT], -30.0), S.FREE)

  def test_found_again_under_another_number(self):
    shadow = S.Shadow()
    look([car(3, -30.0, 3.5, V)], shadow=shadow)
    self.assertEqual(look([car(4, -31.0, 3.4, V)], seconds=0.2, shadow=shadow, t=11.6)["lost"], [])

  def test_behind_a_truck(self):
    """A truck beside us in the third lane does not hide the left one, one that follows in the left lane does what is behind it"""
    out = look([car(5, -25.0, 3.5, V, kind=1, length=12.0)])
    left = out["view"][S.LEFT]
    self.assertEqual((at(left, -25.0), at(left, -50.0), at(left, -10.0)), (S.OCCUPIED, S.UNKNOWN, S.FREE))
    self.assertEqual(out["sight"], math.inf)

  def test_somebody_not_seen_just_now_is_no_free_place(self):
    out = look([car(5, -25.0, 3.5, V, sources=0)])
    self.assertEqual(at(out["view"][S.LEFT], -25.0), S.UNKNOWN)

  def test_from_the_third_lane(self):
    """Two want into the same place"""
    straight, over = car(6, -2.0, 7.0, V), car(6, -2.0, 7.0, V, left=-0.9)
    self.assertEqual(look([straight])["verdict"], S.CLEAR)
    self.assertEqual(look([over])["verdict"], S.CONFLICT)

  def test_behind_the_slow_one_we_brake(self):
    """The car that holds us up is the reason, not the danger. Neither is one that is a little slower in the other lane"""
    self.assertEqual(look([car(1, 27.0, 0.0, V - 3.6)])["verdict"], S.CLEAR)
    self.assertEqual(look([car(1, 45.0, 3.5, V - 2.8)])["verdict"], S.CLEAR)
    self.assertEqual(look([car(1, 62.0, 3.5, V - 9.0)])["verdict"], S.CONFLICT)

  def test_the_one_behind_speeds_up(self):
    self.assertEqual(look([car(3, -75.0, 3.5, V + 2.0)])["verdict"], S.CLEAR)
    self.assertNotEqual(look([car(3, -75.0, 3.5, V + 2.0, accel=2.5)])["verdict"], S.CLEAR)

  def test_our_tail_leaves_last(self):
    self.assertEqual(S.way(0.0, 0.0, 0.0), 0.0)
    self.assertEqual(S.way(S.TAKES, 0.0, 0.0), S.WIDTH)
    self.assertAlmostEqual(S.way(1.0, 0.0, 3.0), 3.5)
    self.assertEqual(S.way(3.0, 4.0, 0.0), 0.0)

  def test_what_is_kept(self):
    """An overtaking is one event with what led to it, a slow car ahead a short one and only once"""
    import tempfile

    from openpilot.system.mapweb import overtake_recorder as R
    with tempfile.TemporaryDirectory() as folder:
      shadow, recorder, day = S.Shadow(), R.Recorder(folder, clock=lambda: 1_800_000_000 + t), []
      for i in range(500):
        t = i * 0.2
        signal = 50.0 <= t < 60.0
        lead = (38.0, 80 / 3.6) if 10.0 < t < 58.0 else None
        out = shadow.step(t, V, 0.0, [car(1, 40.0, 0.0, 80 / 3.6)], True, True, lead=lead, set_speed=V + 3.0, signal=signal)
        day.append(recorder.take(t, R.frame(t, V, out, [100, 50], signal, False, False)))
      self.assertEqual(len([n for n in day if n]), 2)
      last, first = R.Shelf(folder).show()
      self.assertEqual((first["why"], last["why"]), ("slow", "signal"))
      self.assertAlmostEqual(first["seconds"], 20, delta=1)
      self.assertAlmostEqual(last["seconds"], 8 + 10 + 6, delta=1)
      event = R.load(last["name"], folder)
      self.assertEqual((len(event["frames"][0]["view"]), len(event["frames"][0]["view"][0])), (4, S.CELLS))
      self.assertFalse({"latitude", "longitude", "gps", "road"} & set(event["frames"][0]))
      for bad in ("../secret", "1800000000.json", "new"):
        with self.assertRaises(ValueError):
          R.load(bad, folder)
      for i in range(R.KEEP + 5):
        recorder.event = event | {"time": 1_900_000_000 + i}
        recorder.close()
      self.assertEqual((len(R.names(folder)), R.names(folder)[0]), (R.KEEP, f"{1_900_000_000 + R.KEEP + 4}.json.gz"))

  def test_what_else_is_worth_a_look(self):
    from openpilot.system.mapweb.overtake_recorder import Watch

    def run(move, seconds=6.0, **more):
      watch, told = Watch(), []
      for i in range(round(seconds / 0.2)):
        t = i * 0.2
        step = {"v": 12.0, "moved": 0.0, "signal": False, "brake": False, "back": None, "op": True, "want": 0.0, "lead": None, "bend": 0.0, "cars": move(t)}
        told += watch.look(t, step | {k: q(t) for k, q in more.items()})
      return told

    def one(number, x, y, v=0.0, over=0.0, kind=2, sure=1):
      return [[number, x, y, v, over, 4.4, kind, 2, sure, 0.0]]
    self.assertEqual(run(lambda t: one(1, 15.0, max(3.5 - t, 0.2), over=-1.0)), [("cut in", 1)])
    self.assertEqual(run(lambda t: one(1, 15.0, 3.5)) + run(lambda t: one(1, 15.0, 0.2)), [])
    self.assertEqual(run(lambda t: one(1, 15.0, max(3.5 - t, 0.2), over=-1.0), bend=lambda t: 0.05), [])  # we turn ourselves
    self.assertEqual(run(lambda t: one(2, 12.0, 15.0 - 6.0 * t, v=-12.0, over=-6.0)), [("across", 2)])
    self.assertEqual(run(lambda t: one(3, -20.0 + 5 * t, -2.5, v=5.0, kind=3)), [("scooter", 3)])
    self.assertEqual(run(lambda t: one(3, 5.0 + 5 * t, -2.5, v=5.0, kind=3)), [])
    self.assertEqual(run(lambda t: [], want=lambda t: -2.5 if t > 2 else 0.0), [("brake", None)])
    self.assertEqual(run(lambda t: [], want=lambda t: -2.5, brake=lambda t: True), [])  # he brakes himself
    nobody = [20.0, 0.1, -3.0, None, False]
    self.assertEqual(run(lambda t: [], lead=lambda t: nobody, want=lambda t: -1.0), [("nobody", None)])
    self.assertEqual(run(lambda t: one(4, 20.0, 0.0), lead=lambda t: [20.0, 0.1, -3.0, 4, True], want=lambda t: -1.0), [])

  def around(self, move, seconds=4.0, v=V, **k):
    """Runs Shadow, Surround and Moments on cars that move(t) gives. Returns (the last eight, what it told)"""
    from openpilot.system.mapweb.surround import Moments, Surround
    shadow, surround, moments, told = S.Shadow(), Surround(), Moments(), []
    for i in range(round(seconds / 0.2) + 1):
      t = i * 0.2
      out = shadow.step(100.0 + t, v, 0.0, move(t), True, k.get("corner", True))
      eight = surround.look(out, v, True, k.get("corner", True), k.get("still", []))
      told += moments.look(t, v, out["cars"], eight, 0.0, False)
    return eight, told

  def test_the_eight_directions(self):
    from openpilot.system.mapweb import surround as A
    eight, told = self.around(lambda t: [])
    self.assertEqual([q[0] for q in eight][:4] + [told], [A.GOOD] * 4 + [[]])
    self.assertEqual(eight[A.RIGHT][:2], [A.PART, "far"])  # nobody has driven there yet: that nothing is reported says nothing
    eight, _ = self.around(lambda t: [], corner=False)
    self.assertEqual({tuple(eight[i][:2]) for i in (A.LEFT, A.BACK_LEFT, A.BACK, A.BACK_RIGHT)}, {(A.NONE, "off")})
    eight, _ = self.around(lambda t: [car(1, -28.0 + 5 * t, -3.3, V + 5.0, kind=3)] if t < 2.0 else [], seconds=2.4)
    self.assertEqual(eight[A.BACK_RIGHT][1], "lost nearing")
    self.assertNotEqual(eight[A.BACK_RIGHT][0], A.GOOD)
    eight, _ = self.around(lambda t: [car(1, -25.0, 0.0, V, kind=1, length=12.0)])
    self.assertEqual(eight[A.BACK][1], "hidden")

  def test_a_queue_beside_us(self):
    """The exit of the readme: 95 km/h, and to the right 20, 25 and 30"""
    from openpilot.system.mapweb import surround as A
    v = 95 / 3.6

    def queue(t):
      return [car(i, 20.0 + 15 * i - (v - q / 3.6) * t % 15, -3.5, q / 3.6) for i, q in enumerate((20, 25, 30), 1)]
    eight, told = self.around(queue, v=v)
    self.assertEqual((eight[A.AHEAD_RIGHT][2], eight[A.AHEAD_RIGHT][4], told), ("queue", 25, [("queue", None)]))
    rail = [q for x in range(60, 560, 60) for q in (x, -18)]
    eight, told = self.around(queue, v=v, still=rail)
    self.assertEqual((eight[A.AHEAD_RIGHT][2], told), ("queue apart", []))  # another road
    self.assertEqual(self.around(lambda t: [car(1, 30.0, -3.5, v - 2.0), car(2, 50.0, -3.5, v - 2.0)], v=v)[1], [])

  def test_who_runs_into_us(self):
    self.assertEqual(self.around(lambda t: [car(1, -50.0 + 14.0 * t, 0.0, 14.0)], seconds=3.0, v=0.0)[1], [("runs into", 1)])
    self.assertEqual(self.around(lambda t: [car(1, -50.0 + 14.0 * t, -3.5, 14.0)], seconds=3.0, v=0.0)[1], [])  # it passes in the next lane
    self.assertEqual(self.around(lambda t: [car(1, -60.0 + 12.0 * t - t * t, 0.0, 12.0 - 2 * t)], seconds=5.0, v=0.0)[1], [])  # stops behind us

  def test_the_one_ahead_leaves(self):
    def leaves(t):
      there = [car(1, 30.0, min(max(t - 1.0, 0.0) * 1.5, 3.5), V, left=1.5 if 1.0 < t < 3.3 else 0.0)]
      return there + ([car(2, 90.0 - 9.0 * t, 0.0, V - 9.0)] if t > 2.2 else [])
    self.assertEqual(self.around(leaves, seconds=5.0)[1], [("shows", 2)])
    self.assertEqual(self.around(lambda t: leaves(t)[:1], seconds=5.0)[1], [])

    def towards(t):  # the alley of 2027-01-02: the road was estimated wrongly for a moment, and cars that come towards us changed lanes
      return [car(1, 60.0 - 11.0 * t, 0.3 if t < 2.0 else 3.4, -6.0), car(2, 60.0 - 5.0 * t, 3.0 if t < 2.0 else 0.0, 0.0)]
    self.assertEqual(self.around(towards, seconds=4.0, v=5.0)[1], [])

  def test_braking_two_ahead_a_truck_and_somebody_who_merges(self):
    self.assertEqual(self.around(lambda t: [car(1, 30.0, 0.0, V), car(2, 65.0, 0.0, V - 2.0, accel=-2.5)])[1], [("next brakes", 2)])
    truck = {"kind": 1, "length": 12.0}
    self.assertEqual(self.around(lambda t: [car(1, -2.0, 2.6, V, **truck)])[1], [("tight", 1)])
    self.assertEqual(self.around(lambda t: [car(1, -2.0, 3.6, V, **truck)])[1], [])
    self.assertEqual(self.around(lambda t: [car(1, 6.0, -4.5 + 0.9 * t, V, left=0.9)], seconds=2.0)[1], [("merges", 1)])
    self.assertEqual(self.around(lambda t: [car(1, 30.0, -4.5 + 0.9 * t, -V, left=0.9)], seconds=1.0)[1], [])  # it comes towards us

  def test_who_is_followed(self):
    from openpilot.system.mapweb.overtake_recorder import followed
    cars = [car(1, 32.2, 0.3, V), car(2, 32.0, 3.5, V), car(3, 60.0, 0.0, V, sure=False)]
    self.assertEqual([followed(Obj(dRel=d, yRel=0.0), cars) for d in (30.0, 45.0, 57.8)], [1, None, None])

  def test_the_lamp(self):
    import json

    from openpilot.system.mapweb.overtake_recorder import lamp
    said = {"on": "left", "by": "overtake", "driver": ""}, {"on": "", "driver": "left"}, {"on": "right", "driver": ""}
    self.assertEqual([lamp(json.dumps(q).encode()) for q in said], [True, True, False])

  def test_the_pages(self):
    import json
    import tempfile
    import threading
    import urllib.error
    import urllib.request
    from types import SimpleNamespace as Any

    from openpilot.system.mapweb import overtake_recorder as R
    from test_mapweb import server
    with tempfile.TemporaryDirectory() as folder:
      http = server.Server(("127.0.0.1", 0), server.make_handler(None, Any(), shelf=R.Shelf(folder)))
      threading.Thread(target=http.serve_forever, daemon=True).start()

      def get(path):
        return urllib.request.urlopen(f"http://127.0.0.1:{http.server_address[1]}{path}", timeout=5).read()
      self.assertIn("行車回放", get("/replay").decode())
      self.assertIn("每日觸發次數", get("/shadow").decode())
      self.assertEqual(json.loads(get("/replay/list")), [])
      with self.assertRaises(urllib.error.HTTPError):
        get("/replay/../../etc/passwd")
      http.shutdown()
      http.server_close()

  def test_it_cannot_drive(self):
    """It sends nothing, and nothing but the page, the recorder and the report knows of it"""
    for name in ("overtake_shadow.py", "overtake_recorder.py", "surround.py"):
      text = (ROOT / "openpilot/system/mapweb" / name).read_text()
      self.assertIsNone(re.search(r"PubMaster|pub_sock|sendcan|\.send\(|put_bool|\.put\(|put_nonblocking", text), name)
    users = [p.name for p in (ROOT / "openpilot").rglob("*.py") if re.search(r"overtake_shadow|overtake_recorder", p.read_text(errors="ignore"))]
    self.assertEqual(sorted(users), ["overtake_recorder.py", "overtake_shadow.py", "process_config.py", "selfdrived.py", "server.py", "surround.py"])


if __name__ == "__main__":
  unittest.main()
