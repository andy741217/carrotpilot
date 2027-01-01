"""The vehicles of the vision page: one number each, parked ones that stand still, the lead, brake lamps"""
import math
import random
import unittest
from types import SimpleNamespace as Obj

from openpilot.system.mapweb.traffic import Traffic


def vehicle(number, d, y, ahead, left=0.0, kind=2, sources=2, sure=True, accel=0.0, length=4.4):
  return Obj(number=number, x=d + 2.1, y=y, ahead=ahead, left=left, kind=kind, sources=sources, sure=sure, accel=accel, length=length)


class Road:
  def __init__(self, v=10.0, turn=0.0):
    self.traffic, self.v, self.turn, self.t = Traffic(), v, turn, 10.0

  def go(self, *vehicles, leads=(), cycles=1):
    for _ in range(cycles):
      self.t += 0.05
      out = self.traffic.update(vehicles, leads, self.v, self.turn, self.t)
    return out


class TestTraffic(unittest.TestCase):
  def test_who_drives(self):
    road = Road()
    out = road.go(vehicle(1, 30, 0, 10), vehicle(2, 20, 3.5, -12), vehicle(3, -20, 3.5, 14, kind=3), vehicle(4, 40, 0, 10, sure=False), cycles=10)
    self.assertEqual([(q[0], q[3], q[4], q[5]) for q in out], [(1, "sedan", False, False), (2, "sedan", True, False), (3, "scooter", False, False)])

  def test_a_long_one_is_large(self):
    out = Road().go(vehicle(1, 30, 0, 10, kind=1, length=9), vehicle(2, 50, 0, 10, kind=1), vehicle(3, 70, 0, 10, kind=0), cycles=10)
    self.assertEqual({q[0]: q[3] for q in out}, {1: "large", 2: "sedan", 3: None})

  def test_parked_ones_stand_still_and_stay_when_we_have_passed(self):
    random.seed(2)
    road, x, seen = Road(), 30.0, []
    for _ in range(160):
      x -= 0.5
      near = [vehicle(7, x + random.gauss(0, 0.6), -4 + random.gauss(0, 0.2), 0.3, sources=4)] if x > 2 else []
      seen.append((x, road.go(*near)))
    there = [(x, q[0]) for x, q in seen if q]
    self.assertTrue(all(len(q) == 1 and q[0][5] for _, q in seen[6:130]))
    self.assertLess(max(abs(q[1] - x) for x, q in there[20:]), 0.8)
    steps = [abs(b[1][1] - a[1][1] + 0.5) for a, b in zip(there[20:], there[21:], strict=False)]
    self.assertLess(max(steps), 0.15)
    self.assertEqual(seen[-1][1], [])  # far behind us

  def test_parked_while_we_turn(self):
    road = Road(v=5.0, turn=0.4)
    first = road.go(vehicle(7, 10, -3, 0, sources=4), cycles=1) or None
    self.assertIsNone(first)  # a glimpse
    road = Road(v=5.0)
    road.go(vehicle(7, 10, 3, 0, sources=4), cycles=7)
    road.turn = math.pi / 2
    out = road.go(cycles=18)
    self.assertAlmostEqual(out[0][7], -math.pi / 2 * 0.9, delta=0.05)

  def test_parked_ones_that_seem_to_drive_along_to_the_camera(self):
    road = Road()
    self.assertTrue(all(q[5] for q in road.go(vehicle(1, 30, -4, 0.5, sources=4), cycles=8) + road.go(vehicle(1, 30, -4, 4.5, sources=4), cycles=30)))

  def test_the_same_parked_one_under_a_new_number(self):
    road = Road(v=0.0)
    road.go(vehicle(7, 10, -4, 0, sources=4), cycles=8)
    road.go(cycles=6)
    self.assertEqual(len(road.go(vehicle(8, 10.8, -4.1, 0, sources=4), cycles=5)), 1)

  def test_parked_ones_stand_along_the_road_and_not_in_each_other(self):
    road = Road(v=0.5, turn=0.3)
    road.go(vehicle(7, 20, -4, 0, sources=4), vehicle(8, 23, -4.3, 0, sources=4), vehicle(9, 27, -4, 0, sources=4), cycles=10)
    road.turn = 0.0
    out = road.go(vehicle(7, 20, -4, 0, sources=4), vehicle(8, 23, -4.3, 0, sources=4), vehicle(9, 27, -4, 0, sources=4), cycles=100)
    self.assertEqual([q[0] for q in out], [9, 7])
    self.assertLess(max(abs(q[7]) for q in out), 0.01)

  def test_one_that_drove_and_stops_is_not_parked(self):
    road = Road()
    road.go(vehicle(1, 30, 0, 10), cycles=10)
    out = road.go(vehicle(1, 30, 0, 0), cycles=5)
    self.assertEqual([(q[0], q[5], q[8]) for q in out], [(1, False, True)])

  def test_a_parked_one_drives_off(self):
    road = Road(v=0.0)
    self.assertTrue(road.go(vehicle(1, 10, -4, 0, sources=4), cycles=8)[0][5])
    out = road.go(vehicle(1, 10, -4, 4.0), cycles=35)
    self.assertEqual([(q[0], q[5]) for q in out], [(1, False)])

  def test_the_lead(self):
    road = Road()
    out = road.go(vehicle(1, 30, 0.2, 10), leads=[(31.5, 0.0)], cycles=10)
    self.assertEqual([(q[0], q[9]) for q in out], [(1, True)])
    out = road.go(leads=[(31.5, 0.0)])
    self.assertEqual([(q[0], q[9], q[3]) for q in out], [(-1, True, None)])

  def test_brake_lamps(self):
    road = Road()
    for accel, lit in ((0.0, False), (-1.5, True), (-0.6, True), (0.0, False), (-0.6, False)):
      self.assertEqual(road.go(vehicle(1, 30, 0, 10, accel=accel), cycles=8)[0][8], lit)

  def test_across_it_points_where_it_goes(self):
    out = Road().go(vehicle(1, 15, 8, 0.0, -8.0), cycles=10)
    self.assertAlmostEqual(out[0][7], -math.pi / 2)
    self.assertIsNone(Road().go(vehicle(1, 30, 0, 10, 0.5), cycles=10)[0][7])

  def test_never_in_our_own_car(self):
    self.assertEqual(Road().go(vehicle(1, -4, 0.2, 10), cycles=10), [])


if __name__ == "__main__":
  unittest.main()
