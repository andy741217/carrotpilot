"""Is there room in the left lane: what one target is, its trends, and every reason against a lane change"""
import unittest
from types import SimpleNamespace as Obj

from openpilot.sunnypilot.selfdrive.controls.lib.lane_gap import LaneGap
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import CARS

KPH = 1 / 3.6
US = 100 * KPH


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure)


class Road:
  """Cars: [m from our front bumper to its rear one, m to the left, m/s, m/s^2, m/s to the left]"""
  def __init__(self, *cars, lead=80):
    self.cars, self.gap, self.t, self.lead, self.lost = [list(c) for c in cars], LaneGap(), 10.0, lead * KPH, False
    self.sure, self.standing = True, ()

  def go(self, seconds, steer=0.0):
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      for c in self.cars:
        c[0] += (c[2] - US) * 0.05
        c[1] += c[4] * 0.05
        c[2] += c[3] * 0.05
      seen = [] if self.lost else [vehicle(c[0], c[1], c[2], accel=c[3], number=i, sure=self.sure) for i, c in enumerate(self.cars)]
      points = [Obj(measured=True, radarSource="frontRadar", dRel=d, yRel=y, vRel=-US) for d, y in self.standing]
      self.gap.update(seen, US, steer, 0.0, self.t, points)
    return self

  def why(self, begin=True):
    return self.gap.problem(US, self.lead, begin, self.t)


def behind(gap, speed, speeds_up=0.0, side=3.5, over=0.0):
  return [-gap - CARS, side, speed * KPH, speeds_up, over]


def ahead(gap, speed, speeds_up=0.0, side=3.5, over=0.0):
  return [gap, side, speed * KPH, speeds_up, over]


class TestLaneGap(unittest.TestCase):
  def test_behind(self):
    for car, begin, go_on in ((behind(60, 100), "", ""), (behind(25, 100), "car behind", "car behind"), (behind(70, 130), "car behind", ""),
                              (behind(90, 120), "", ""), (behind(50, 90), "", ""), (behind(0, 100), "car behind", "car behind"),
                              (behind(75, 160), "car behind", "car behind")):
      with self.subTest(car=car):
        road = Road(car).go(0.15)
        self.assertEqual((road.why(), road.why(False)), (begin, go_on))

  def test_one_that_speeds_up_counts_earlier(self):
    steady, faster = Road(behind(63, 110)).go(1), Road(behind(63, 110, 2.0)).go(1)
    self.assertEqual(steady.why(), "")
    self.assertEqual(faster.why(), "car behind speeds up")

  def test_ahead(self):
    for car, begin, go_on in ((ahead(50, 100), "", ""), (ahead(40, 81), "no faster there", ""), (ahead(90, 60), "slow car there", ""),
                              (ahead(25, 60), "no faster there", "slow car there"), (ahead(5, 110), "car beside", "car beside"), (ahead(120, 95), "", "")):
      with self.subTest(car=car):
        road = Road(car).go(0.15)
        self.assertEqual((road.why(), road.why(False)), (begin, go_on))

  def test_one_ahead_that_brakes(self):
    self.assertEqual(Road(ahead(50, 110)).go(1).why(), "")
    self.assertNotEqual(Road(ahead(50, 110, -5.0)).go(1).why(), "")

  def test_from_the_third_lane(self):
    self.assertEqual(Road(ahead(20, 90, side=7.0)).go(1).why(), "")
    self.assertNotEqual(Road(ahead(20, 90, side=8.0, over=-1.0)).go(1).why(), "")
    self.assertNotEqual(Road(behind(10, 110, side=8.0, over=-1.0)).go(1).why(), "")

  def test_what_is_not_in_the_way(self):
    for car in (behind(20, 110, side=0.0), behind(20, 110, side=-3.5), ahead(40, 80, side=0.0), ahead(40, -90, side=5.0), ahead(40, 0, side=5.3)):
      with self.subTest(car=car):
        self.assertEqual(Road(car).go(1).why(), "")
    self.assertEqual(Road().go(1).why(), "")

  def test_something_stands_in_that_lane(self):
    self.assertEqual(Road(ahead(100, 0)).go(1).why(), "something stands there")

  def test_cones_or_a_barrier_in_that_lane(self):
    for place, want in (((40.0, 3.5), "something stands there"), ((40.0, 6.0), ""), ((40.0, 0.0), ""), ((120.0, 3.5), "")):
      road = Road()
      road.standing = [place]
      self.assertEqual(road.go(1).why(), want)

  def test_the_rail_beyond_that_lane_while_we_point_at_it(self):
    """2027-01-01: 1.5 m over and turned to the left, it seemed to stand in the lane 49 m ahead"""
    line = [(0.0, 0.0), (30.0, -1.0), (60.0, -2.1)]
    for y, want in ((3.3, ""), (0.3, "something stands there")):  # the rail, and a cone in the middle of the lane
      gap = LaneGap()
      for i in range(20):
        gap.update((), 24.0, -0.6, 1.5, i * 0.05, [Obj(measured=True, radarSource="frontRadar", dRel=49.0, yRel=y, vRel=-24.0)], line)
      self.assertEqual(gap.problem(24.0, 22.0, False, gap.t), want)

  def test_one_glimpse_stops_nothing_that_has_begun(self):
    road = Road(behind(20, 130))
    road.sure = False
    self.assertEqual((road.go(0.05).why(), road.why(False)), ("car behind", ""))

  def test_gone_is_gone(self):
    road = Road(behind(20, 130)).go(1)
    road.lost = True
    self.assertEqual(road.go(0.1).why(), "")


if __name__ == "__main__":
  unittest.main()
