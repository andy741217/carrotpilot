"""The room on both sides of our way, see narrow.py"""
import math
import pathlib
import unittest
from types import SimpleNamespace as Obj

from openpilot.sunnypilot.selfdrive.controls.lib.narrow import HALF, MOST, Narrow, ease, speed_for

ROOT = pathlib.Path(__file__).parents[2]
V = 40 / 3.6


def parked(x, y, kind=2, ahead=0.0, sources=5):
  return Obj(number=1, x=x, y=y, ahead=ahead, left=0.0, length=4.4, kind=kind, sources=sources, sure=True)


def drive(things, vehicles=(), v=V, seconds=2.0, steer=0.0, until=30.0, way=None):
  """Towards what stands at (m ahead of where we are at the end + until, m to the left)"""
  narrow, t = Narrow(), 100.0
  n = round(seconds * 20)
  for i in range(n + 1):
    left = (n - i) * v * 0.05 + until
    narrow.update([(left + x, y) for x, y in things], [parked(left + k.x, k.y, k.kind, k.ahead, k.sources) for k in vehicles], v, steer, t, way)
    t += 0.05
  return narrow


class TestNarrow(unittest.TestCase):
  def test_poles_on_both_sides(self):
    narrow = drive([(0.0, 1.6), (1.0, -1.7)])
    distance, left, right, speed, accel = narrow.show
    self.assertAlmostEqual(distance, 30.0, delta=2.0)
    self.assertAlmostEqual(left, 1.6 - HALF, delta=0.2)
    self.assertAlmostEqual(right, 1.7 - HALF, delta=0.2)
    self.assertLess(speed, 25 / 3.6)
    self.assertTrue(-MOST <= accel < 0.0)

  def test_one_side_is_no_narrow_place(self):
    narrow = drive([(0.0, -1.6)], until=10.0)
    self.assertIsNone(narrow.show)
    self.assertTrue(math.isnan(narrow.sides[0]))
    self.assertAlmostEqual(narrow.sides[1], 0.55, delta=0.2)

  def test_nor_two_sides_far_from_each_other(self):
    self.assertIsNone(drive([(0.0, 1.6), (-15.0, -1.6)]).show)

  def test_parked_cars(self):
    cars = parked(0.0, 2.6), parked(0.0, -2.6)
    self.assertAlmostEqual(drive([], cars).show[1], 2.6 - 0.9 - HALF, delta=0.1)
    self.assertIsNone(drive([], [parked(0.0, 2.6, ahead=V), parked(0.0, -2.6, ahead=V)]).show)  # they drive

  def test_the_way_of_the_model(self):
    """The wheel is turned for a moment, the model goes on straight"""
    straight = [-1.5, 10.0, 50.0], [0.0, 0.0, 0.0]
    self.assertAlmostEqual(drive([(0.0, 1.6), (1.0, -1.7)], until=12.0, way=straight).show[1], 0.55, delta=0.2)
    left = [-1.5, 10.0, 50.0], [0.0, 3.0, 3.0]  # between what stands at 1.3 and 4.7 m
    self.assertAlmostEqual(drive([(0.0, 4.7), (1.0, 1.3)], until=12.0, way=left).show[1], 0.65, delta=0.2)
    self.assertIsNone(drive([(0.0, 1.6), (1.0, -1.7)], until=12.0, way=([-1.5, 8.0], [0.0, 0.0])).show)  # beyond its end nothing is known

  def test_a_wall_has_no_middle(self):
    self.assertAlmostEqual(drive([(0.0, -1.7)], [parked(0.0, 1.7, sources=1)]).show[1], 1.7 - HALF, delta=0.1)

  def test_what_seems_to_stand_in_our_way_is_not_for_this(self):
    self.assertIsNone(drive([(0.0, 0.2)]).show)

  def test_a_wide_road_and_a_fast_one(self):
    self.assertIsNone(drive([(0.0, 3.0), (0.0, -3.0)]).show)
    self.assertIsNone(drive([(0.0, 1.6), (0.0, -1.6)], v=90 / 3.6).show)

  def test_slow_enough_already(self):
    self.assertEqual(drive([(0.0, 1.9), (0.0, -1.9)], v=20 / 3.6).show[4], 0.0)

  def test_never_faster(self):
    for room in (0.0, 0.6, 1.0, 2.0, 2.9):
      for v in (2.0, 8.0, 16.0):
        for x in (1.0, 10.0, 40.0):
          self.assertTrue(-MOST <= ease(x, speed_for(room), v) <= 0.0)

  def test_nothing_reads_it(self):
    """Until the logs have shown that it is right"""
    readers = [p for p in (ROOT / "openpilot").rglob("*.py") if "narrow" in (s := p.read_text(errors="ignore")) and
               ("allAround.narrow" in s or "around.narrow" in s or "lib.narrow" in s)]
    self.assertEqual([p.name for p in readers if p.name != "narrow.py"], ["all_aroundd.py"])


if __name__ == "__main__":
  unittest.main()
