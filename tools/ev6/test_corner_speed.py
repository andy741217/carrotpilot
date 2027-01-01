"""Offline tests: the speed into the turns of a route, and what is learned from them (selfdrive/navigation/corner_speed.py)."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np

from openpilot.selfdrive.navigation import corner_speed as corner, route

ROOT = Path(__file__).resolve().parents[2] / "openpilot"
spec = importlib.util.spec_from_file_location("corner_tiles", ROOT / "selfdrive/ui/mici/onroad/map_tiles.py")
tiles = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tiles)
METER = 1 / 111319.49
BASE = route.turn_base("turn", "right", 90.0)


def degrees(*points):
  return np.array([120.0, 0.0]) + np.array(points, dtype=float) * METER


def crossing(own=(2, 11), other=(2, 11), other_east=0.0):
  """Roads for a car that drives north to a crossing at 0, 0. (lanes, class of the map)"""
  def way(points, lanes, kind):
    return degrees(*points)[:, ::-1], lanes, kind, False
  ways = [way([(0, -100), (0, 0), (0, 100)], *own), way([(-100 + other_east, 0), (other_east, 0), (100 + other_east, 0)], *other)]
  return tiles.gather([Obj(near=lambda *args: ways)], 0.0, 120.0)


def corners(roads, memory=None):
  c = corner.Corners.__new__(corner.Corners)
  c.loader, c.memory, c.earth = Obj(roads=roads, update=lambda *args: None), memory or corner.Memory("/nonexistent/x"), tiles.EARTH
  return c


INTO, OUT = degrees((0, -80), (0, 0)), degrees((0, 0), (80, 0))


class TestRule(unittest.TestCase):
  def test_width_of_the_narrower_road(self):
    for own, other, wide in (((2, 11), (2, 11), 8.4), ((6, 5), (2, 11), 8.4), ((1, 11), (6, 5), 4.0), ((6, 5), (6, 5), None)):
      entry = corners(crossing(own, other)).route(BASE, INTO, OUT, 90.0, "right", 50.0)
      speed = entry["distance"]
      if wide is not None:
        self.assertAlmostEqual(speed * 3.6, 15.0, delta=0.1)
      else:
        self.assertEqual(speed, BASE)
    middle = corners(crossing((3, 9), (3, 9))).route(BASE, INTO, OUT, 90.0, "right", 50.0)["distance"]
    self.assertTrue(14 / 3.6 < middle < BASE)

  def test_as_before_without_a_map(self):
    for roads, distance in ((None, 50.0), (crossing(), 250.0), (tiles.gather([], 0.0, 120.0), 50.0), (crossing(other_east=500.0), 50.0)):
      self.assertEqual(corners(roads).route(BASE, INTO, OUT, 90.0, "right", distance)["distance"], BASE)

  def test_sharper_is_slower_and_never_faster_than_before(self):
    roads, last = crossing(), 99.0
    for angle in (30.0, 60.0, 90.0, 120.0, 150.0):
      base = route.turn_base("turn", "right", angle)
      speed = corners(roads).route(base, INTO, OUT, angle, "right", 50.0)["distance"]
      self.assertLessEqual(speed, min(base, last))
      self.assertGreaterEqual(speed, corner.LEAST)
      last = speed

  def test_google(self):
    c = corners(crossing((6, 5), (2, 11)))
    here = degrees((0, -40))[0]
    self.assertAlmostEqual(c.ahead(BASE, here, 0.0, "right", 40.0)["distance"] * 3.6, 15.0, delta=0.1)
    self.assertAlmostEqual(c.ahead(BASE, here, 0.0, "left", 46.0)["distance"] * 3.6, 15.0, delta=0.1)  # its distance is rough
    for course, distance in ((None, 40.0), (0.0, 90.0), (0.0, 10.0)):  # no course, too far, no road leaves there
      self.assertEqual(c.ahead(BASE, here, course, "right", distance)["distance"], BASE)

  def test_the_planner_gets_it(self):
    entry = corners(crossing()).route(BASE, INTO, OUT, 90.0, "right", 50.0)
    def sm(distance, *more):
      class Sm(dict):
        seen = alive = valid = {"navInstruction": True}
        logMonoTime = {"navInstruction": int(100e9)}
      return Sm(navInstruction=Obj(maneuverDistance=distance, maneuverType="turn", maneuverModifier="right",
                                   allManeuvers=[Obj(type="slow", modifier="90"), *more]), carState=Obj(vEgo=8.0, steeringAngleDeg=0.0))
    known, before = Obj(**entry), route.TurnSpeed().update(sm(10.0), 100.0)
    self.assertEqual(before, BASE)
    self.assertAlmostEqual(route.TurnSpeed().update(sm(10.0, known), 100.0) * 3.6, 15.0, delta=0.1)
    speeds = [route.TurnSpeed().update(sm(d, known), 100.0) for d in (150.0, 60.0, 30.0, 12.0)]
    self.assertEqual(speeds, sorted(speeds, reverse=True))
    self.assertGreater(speeds[0], 13.9)  # nothing to brake for yet at 50 km/h
    for bad in (Obj(type="speed", modifier="x", distance=3.0), Obj(type="speed", modifier="12|a|b", distance=float("nan")),
                Obj(type="speed", modifier="12|a|b", distance=99.0), Obj(type="else", modifier="12|a|b", distance=3.0)):
      self.assertEqual(route.TurnSpeed().update(sm(10.0, bad), 100.0), BASE)


class TestMemory(unittest.TestCase):
  def setUp(self):
    self.folder = tempfile.TemporaryDirectory()
    self.path = str(Path(self.folder.name) / "m.json")
    self.memory = corner.Memory(self.path)

  def tearDown(self):
    self.folder.cleanup()

  def test_slower_after_a_hard_turn(self):
    self.memory.learn("narrow", "a", 4.0, 4.0, True)
    self.assertAlmostEqual(self.memory.factor("narrow", "a"), 0.92)
    self.assertAlmostEqual(self.memory.factor("narrow", "b"), 0.96)  # another junction learns half of it
    self.assertEqual(self.memory.factor("wide", "b"), 1.0)
    self.memory.learn("narrow", "c", 4.0, 7.0, True)  # the driver was much faster: that says nothing about 4 m/s
    self.assertAlmostEqual(self.memory.factor("narrow", "c"), 0.96)

  def test_faster_only_when_it_was_driven(self):
    self.memory.learn("narrow", "a", 4.0, 3.0, False)
    self.memory.learn("narrow", "a", 4.0, 4.0, None)
    self.assertEqual(self.memory.factor("narrow", "a"), 1.0)
    self.memory.learn("narrow", "a", 4.0, 4.0, False)
    self.assertAlmostEqual(self.memory.factor("narrow", "a"), 1.04)

  def test_limits(self):
    for hard in (True, False):
      for _ in range(50):
        self.memory.learn("narrow", "a", 4.0, 4.0, hard)
      speed = corner.speed(BASE, 90.0, 8.4, self.memory, "a")
      self.assertLessEqual(speed, BASE)
      self.assertGreaterEqual(speed, corner.LEAST - 1e-9)
    for i in range(corner.JUNCTIONS + 20):
      self.memory.learn("narrow", str(i), 4.0, 4.0, False)
    self.assertEqual(len(self.memory.junctions), corner.JUNCTIONS)

  def test_file(self):
    self.memory.learn("narrow", "a", 4.0, 4.0, True)
    self.memory.save()
    other = corner.Memory(self.path)
    other.load()
    self.assertAlmostEqual(other.factor("narrow", "a"), 0.92)
    for text in ("", "{", "[]", '{"version": 1, "kinds": {"narrow": NaN}, "junctions": {}}', '{"version": 9, "kinds": {}, "junctions": {}}'):
      Path(self.path).write_text(text)
      other.seen = None
      other.load()
      self.assertEqual(other.factor("narrow", "a"), 1.0, text)


class TestWatch(unittest.TestCase):
  def turn(self, late=0.25, share=0.6, v=4.0, side=1, hand=False, steering=True, distance=10.0, said=None, peak=200.0):
    """A turn of the wheel that is so late behind the model"""
    watch, out = corner.Watch(), []

    def asked(t):
      return side * float(np.interp(t, [1, 3, 5, 7], [0, peak, peak, 0]))
    for i in range(200):
      t = i * 0.05
      if i % 20 == 0:
        watch.ask(t, distance - 4.0 * (t - 1.5), said or ("left" if side > 0 else "right"), 4.0, "narrow", "x")
      result = watch.update(t, asked(t - late), asked(t), side * share, v, steering, hand)
      if result is not None:
        out.append(result)
    return out

  def test_judges(self):
    for side in (1, -1):
      self.assertEqual([r[4] for r in self.turn(side=side)], [False])
      self.assertEqual([r[4] for r in self.turn(side=side, share=1.0)], [True])
      self.assertEqual([r[4] for r in self.turn(side=side, late=0.8)], [True])
      self.assertEqual([r[4] for r in self.turn(side=side, share=0.9)], [None])
      self.assertEqual([r[4] for r in self.turn(side=side, hand=True)], [None])  # who helps hides how hard it was
    self.assertEqual(self.turn()[0][:4], ("narrow", "x", 4.0, 4.0))

  def test_only_turns_of_the_route(self):
    for change in ({"steering": False}, {"distance": 200.0}, {"said": "right"}, {"peak": 50.0}):
      self.assertEqual(self.turn(**change), [], change)


if __name__ == "__main__":
  unittest.main()
