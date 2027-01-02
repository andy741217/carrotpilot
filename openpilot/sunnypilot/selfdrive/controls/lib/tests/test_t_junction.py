"""The rule for T junctions: that it finds them on the map, whom it waits for, that it never says "free", and that nothing drives by it"""
import math
import pathlib
import unittest
from types import SimpleNamespace as Obj

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import sight as st, t_junction as tj

KPH = 1 / 3.6


def roads(*lines):
  """[(points east / north, lanes, half, one way)], like map_tiles.Roads"""
  center, half, spans, kinds, n = [], [], [], [], 0
  for points, lanes, wide, single in lines:
    p = np.array(points, dtype=float)
    center.append(p)
    half.append(np.full(len(p), wide))
    spans.append((n, n + len(p)))
    kinds.append((lanes, 11, single))
    n += len(p)
  return tj.Map(Obj(center=np.vstack(center), half=np.concatenate(half), spans=spans, kinds=kinds))


STREET = ([(0, -100), (0, 1.5)], 2, 4.2, False)  # the map lets each road run 1.5 m past its end
MAIN = ([(-150, 0), (150, 0)], 2, 5.0, False)


def t(role=tj.STEM, edge=10.0, side=None, own=2, other=2, half=5.0):
  return tj.Junction(edge + 5.0, edge, 3, role, side, own, other, half)


def other(x, y, ahead=0.0, left=0.0, number=1, trust=10, sources=2, sure=True):
  return Obj(x=x, y=y, ahead=ahead * KPH, left=left * KPH, length=4.4, number=number, trust=trust, sources=sources, sure=sure)


def ask(junction, way, *others, v=10, gas=False, brake=False, rule=None, now=0.0, corner=True, **more):
  CS = Obj(vEgo=v * KPH, gasPressed=gas, brakePressed=brake)
  return (rule or tj.TJunction()).decide(CS, junction, way, Obj(vehicles=others, corner=corner), now, **more)


class TestMap(unittest.TestCase):
  def test_our_road_ends(self):
    j = roads(STREET, MAIN).next((0, -50), 0)
    self.assertEqual((j.role, j.roads), (tj.STEM, 3))
    self.assertAlmostEqual(j.distance, 50, delta=2)
    self.assertAlmostEqual(j.edge, 45, delta=2)

  def test_a_side_road(self):
    for course, x, side in ((90, -60, tj.RIGHT), (270, 60, tj.LEFT)):
      j = roads(STREET, MAIN).next((x, 0), course)
      self.assertEqual((j.role, j.side), (tj.THROUGH, side))
      self.assertAlmostEqual(j.distance, 60, delta=3)

  def test_split_at_the_junction(self):
    """OpenStreetMap often cuts a street at each junction, and somewhere between"""
    m = roads(([(0, -100), (0, -38.5)], 2, 4.2, False), ([(0, -41.5), (0, 1.5)], 2, 4.2, False),
              ([(-150, 0), (1.5, 0)], 2, 5.0, False), ([(-1.5, 0), (150, 0)], 2, 5.0, False))
    self.assertEqual(m.next((0, -80), 0).role, tj.STEM)
    self.assertAlmostEqual(m.next((0, -80), 0).distance, 80, delta=3)
    self.assertEqual(m.next((-60, 0), 90).role, tj.THROUGH)

  def test_divided_main_road(self):
    m = roads(([(0, -100), (0, 9.5)], 2, 4.2, False), ([(-150, 0), (150, 0)], 2, 4.5, True), ([(150, 8), (-150, 8)], 2, 4.5, True))
    self.assertEqual(m.next((0, -50), 0).role, tj.STEM)

  def test_slanted(self):
    for degrees in (60, 120):
      a = math.radians(degrees)
      main = ([(-150 * math.sin(a), -150 * math.cos(a)), (150 * math.sin(a), 150 * math.cos(a))], 2, 5.0, False)
      self.assertEqual(roads(STREET, main).next((0, -50), 0).role, tj.STEM, degrees)

  def test_no_t(self):
    cross = roads(([(0, -100), (0, 100)], 2, 4.2, False), MAIN).next((0, -50), 0)
    self.assertEqual((cross.role, cross.roads), (None, 4))
    self.assertIsNone(roads(STREET, ([(-1.5, 0), (150, 0)], 2, 4.2, False)).next((0, -50), 0))  # a bend
    self.assertIsNone(roads(STREET).next((0, -50), 0))
    self.assertIsNone(roads(STREET, MAIN).next((60, -50), 0))  # beside every road
    self.assertIsNone(tj.Map(Obj(center=np.empty((0, 2)), half=np.empty(0), spans=[], kinds=[])).next((0, 0), 0))


class TestDecision(unittest.TestCase):
  def test_whom_we_wait_for(self):
    left, right, toward = other(6, 20, left=-40), other(9, -20, left=40), other(40, 3, ahead=-45)
    for junction, way, who, want in (
      (t(), tj.RIGHT, left, tj.YIELD), (t(), tj.RIGHT, right, tj.SLOW), (t(), tj.LEFT, left, tj.YIELD), (t(), tj.LEFT, right, tj.YIELD),
      (t(), None, right, tj.YIELD),
      (t(tj.THROUGH, side=tj.LEFT), tj.LEFT, toward, tj.YIELD), (t(tj.THROUGH, side=tj.LEFT), tj.ON, toward, tj.PASS),
      (t(tj.THROUGH, side=tj.RIGHT), tj.ON, right, tj.PASS), (t(tj.THROUGH, side=tj.RIGHT, other=4), tj.ON, right, tj.YIELD)):
      with self.subTest(junction=junction.role, way=way, who=(who.x, who.y)):
        state = ask(junction, way, who).state
        self.assertEqual(state, tj.LOOK if want == tj.SLOW else want)

  def test_what_does_not_count(self):
    for k in (other(6, 20, left=40), other(6, 20), other(-3, 20, left=-40), other(6, 20, left=-40, trust=2), other(6, 20, left=-40, sure=False)):
      self.assertNotEqual(ask(t(), tj.RIGHT, k).state, tj.YIELD)

  def test_never_free(self):
    """Standing and nobody seen: it waits for the driver, whatever happens"""
    rule = tj.TJunction()
    for i in range(600):
      a = ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=i / 20)
      self.assertEqual((a.state, a.wait), (tj.HOLD, True))
    self.assertLess(a.seen, a.need)
    self.assertEqual(ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=31, gas=True).state, tj.GO)
    # from then on it does not stop us in the way of somebody
    self.assertEqual(ask(t(edge=-1.0), tj.RIGHT, other(3, 15, left=-40), v=8, rule=rule, now=32).state, tj.GO)
    self.assertNotEqual(ask(t(edge=1.0), tj.RIGHT, other(3, 15, left=-40), v=0, rule=rule, now=33, brake=True).state, tj.GO)

  def test_hidden_for_a_moment(self):
    rule = tj.TJunction()
    self.assertEqual(ask(t(edge=2.0), tj.RIGHT, other(5, 25, left=-40), v=0, rule=rule).state, tj.YIELD)
    self.assertEqual(ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=0.5).state, tj.YIELD)
    self.assertEqual(ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=2.0).state, tj.YIELD)
    self.assertEqual(ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=3.0).state, tj.HOLD)

  def test_a_light_or_a_queue(self):
    self.assertEqual(ask(t(), tj.RIGHT, other(6, 20, left=-40), control=tj.LIGHT).state, tj.NONE)
    self.assertFalse(ask(t(edge=8.0), tj.RIGHT, v=0, lead=True).wait)
    self.assertIsNone(ask(t(), tj.RIGHT).accel)  # not known what there is: slower, but no stop out of nothing

  def test_no_radar(self):
    self.assertIn("no radar", ask(t(edge=2.0), tj.RIGHT, v=0, corner=False).why)

  def test_too_late(self):
    a = ask(t(edge=2.0), tj.RIGHT, other(3, 12, left=-40), v=25)
    self.assertEqual((a.state, a.accel), (tj.LATE, None))

  def test_speed(self):
    for control, want in ((None, 15), (tj.GIVE_WAY, 10), (tj.STOP, 0)):
      self.assertAlmostEqual(ask(t(edge=3.0), tj.RIGHT, control=control).speed * 3.6, want)
    self.assertGreater(ask(t(edge=100.0), tj.RIGHT).speed * 3.6, 45)
    self.assertIsNone(ask(t(tj.THROUGH, side=tj.LEFT), tj.ON, v=50).speed)      # 10 m wide: no slower
    self.assertAlmostEqual(ask(t(tj.THROUGH, edge=3.0, side=tj.LEFT, half=4.2), tj.ON).speed * 3.6, 30)

  def drive(self, speed, x, y, other_speed, way=tj.RIGHT, error=0.0, control=None):
    """We drive up to the junction by what the rule says, somebody comes. (did the boxes touch, our last speed, the states)"""
    rule, v, edge, a, states = tj.TJunction(), speed * KPH, 40.0, 0.0, []
    touched, hx, hy, hv = False, 40.0 + x, y, other_speed * KPH
    for i in range(400):
      seen = [other(hx, hy, left=-math.copysign(other_speed, y))] if abs(hy) < tj.SEEN else []
      got = ask(t(edge=edge + error), way, *seen, v=v * 3.6, rule=rule, now=i / 20, control=control)
      states.append(got.state)
      want = min(0.5, (got.speed - v) if got.speed is not None else 0.5, got.accel if got.accel is not None else 0.5)
      a += max(min(want - a, 0.2), -0.2)
      v = 0.0 if got.wait else max(v + a * 0.05, 0.0)
      edge, hx, hy = edge - v * 0.05, hx - v * 0.05, hy - math.copysign(hv, y) * 0.05
      touched |= -4.68 - 0.95 < hx < 0.95 and abs(hy) < 0.95 + 2.2
    return touched, v, states

  def test_drives_up_to_it(self):
    """Scooters, cars and fast ones, at every moment, and a map that is off by 5 m. What we can't stop for in time it has to say"""
    for error in (-5.0, 0.0, 5.0):
      for other_speed in (20, 35, 50):
        for away in range(10, 130, 4):
          touched, _, states = self.drive(40, 2.0, away, other_speed, error=error)
          if touched:
            self.assertIn(tj.LATE, states)

  def test_a_stop_is_what_helps(self):
    """With a stop and the driver who looks nobody is met, as long as the map has the junction where it is or nearer"""
    for error in (-5.0, 0.0):
      for other_speed in (20, 35, 50):
        for away in range(10, 130, 4):
          touched, v, states = self.drive(40, 2.0, away, other_speed, error=error, control=tj.STOP)
          self.assertFalse(touched, (error, other_speed, away))
          self.assertEqual(v, 0.0)
          self.assertIn(states[-1], (tj.HOLD, tj.YIELD))

  def test_nothing_drives_by_it(self):
    root = pathlib.Path(tj.__file__).parents[5]
    users = [p.name for d in ("openpilot", "tools/ev6") for p in (root / d).rglob("*.py") if "t_junction" in p.read_text(errors="ignore")]
    self.assertEqual(sorted(users), ["t_junction_sim.py", "test_t_junction.py"])
    users = [p.name for d in ("openpilot", "tools/ev6") for p in (root / d).rglob("*.py") if "lib.sight import" in p.read_text(errors="ignore")]
    self.assertEqual(sorted(users), ["t_junction.py", "t_junction_sim.py", "test_t_junction.py"])  # the last one is this line


def sight(*vehicles, wall=(), seconds=1.0, rule=None):
  s = rule or st.Sight()
  flat = [round(10 * q) for p in wall for q in p]
  for i in range(round(seconds * 20) + 1):
    s.update(vehicles, flat, 0.0, 0.0, i / 20)
  return s


WALL = [(1.0, 3.0 + i * 0.5) for i in range(12)]  # along the corner to our left, 3 to 8.5 m


class TestSight(unittest.TestCase):
  def test_the_example(self):
    self.assertAlmostEqual(st.compensation(40, 40, 50 * KPH, 6.2), 3.3, delta=0.05)
    self.assertEqual(st.compensation(100, 100, 50 * KPH, 6.2), 0.0)
    self.assertGreater(st.compensation(40, 10, 50 * KPH, 6.2), 5.0)  # something unclear at 10 m

  def test_nothing_hides(self):
    view = sight().get_view_limit(st.LEFT)
    self.assertEqual((view.limit, view.edge), (st.SEEN, None))  # never more than was proven

  def test_a_wall(self):
    s = sight(wall=WALL)
    view = s.get_view_limit(st.LEFT)
    self.assertLess(view.limit, 12.0)
    self.assertIsNotNone(view.edge)
    self.assertEqual(s.get_view_limit(st.RIGHT).limit, st.SEEN)
    self.assertEqual(sight(wall=[(1.0, 5.0)]).get_view_limit(st.LEFT).limit, st.SEEN)  # a pole

  def test_a_parked_car(self):
    parked = other(1.2, -7.0)
    self.assertLess(sight(parked).get_view_limit(st.RIGHT).limit, 20.0)
    self.assertTrue(sight(parked).get_targets()[0].still)

  def test_somebody_further_off_proves_it(self):
    s = sight(other(3, 45, left=-40), seconds=0.1)
    self.assertEqual(s.get_view_limit(st.LEFT).limit, 45.0)
    s.update((), (), 0.0, 0.0, 0.2)
    self.assertEqual(s.get_view_limit(st.LEFT).limit, 45.0)
    s.now = 20.0
    self.assertEqual(s.get_view_limit(st.LEFT).limit, st.SEEN)

  def test_one_radar_alone(self):
    self.assertLess(st.weight(other(3, 9, trust=4)), st.COUNTS)
    self.assertGreaterEqual(st.weight(other(3, 9, trust=6)), st.COUNTS)
    self.assertGreaterEqual(st.weight(other(3, 9, trust=2, sources=3)), st.COUNTS)
    self.assertEqual(sight(other(3, 9, left=-20, trust=3), seconds=0.1).get_view_limit(st.LEFT).clear, 9.0)

  def test_hidden_part_counts(self):
    """Slow, 7 s away: outside of 6.2 s, and it counts as we don't see the rest"""
    slow = other(5, 27, left=-12)
    a = ask(t(edge=2.0), tj.RIGHT, slow, v=0, sight=sight(slow, wall=WALL))
    self.assertEqual(a.state, tj.YIELD)
    self.assertGreater(a.extra, 5.0)
    self.assertAlmostEqual(a.seen + a.extra, a.need)

  def test_gone_where_we_see(self):
    """He turned off: with a free view he is forgotten after a second, behind a wall not before he must have passed"""
    for wall, want in (((), tj.HOLD), (WALL, tj.YIELD)):
      rule, s = tj.TJunction(), sight(wall=wall)
      ask(t(edge=2.0), tj.RIGHT, other(5, 25, left=-20), v=0, rule=rule, sight=s)
      self.assertEqual(ask(t(edge=2.0), tj.RIGHT, v=0, rule=rule, now=2.9, sight=s).state, want)

  def test_creep(self):
    good = {"line_error": 0.3, "view_error": 0.5}
    for bad in ({}, good | {"line_error": 0.6}, good | {"view_error": 1.0}, {"line_error": 0.3}):
      self.assertEqual(ask(t(edge=3.0), tj.RIGHT, v=0, line=3.0, **bad).state, tj.HOLD)
    rule, s = tj.TJunction(), sight(wall=WALL)
    def at(now, line, *who, v=0):
      return ask(t(edge=3.0), tj.RIGHT, *who, v=v, rule=rule, now=now, sight=s, line=line, **good).state
    self.assertEqual(at(0.0, 3.0), tj.CREEP)
    self.assertEqual(at(0.5, 2.7, v=1), tj.CREEP)
    self.assertEqual(at(1.0, 2.5), tj.HOLD)
    self.assertEqual(at(2.0, 2.5), tj.HOLD)   # it showed nothing more
    s.walls = s.walls[:0]
    self.assertEqual(at(2.1, 2.5), tj.CREEP)  # now it does
    self.assertEqual(at(2.2, 2.3, other(4, 20, left=-40), v=1), tj.YIELD)
    self.assertEqual(ask(t(edge=0.9), tj.RIGHT, v=0, line=0.9, **good).state, tj.HOLD)  # too near to the lane


if __name__ == "__main__":
  unittest.main()
