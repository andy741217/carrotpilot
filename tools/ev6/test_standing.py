"""Guard rails and single things beside the road on the vision page, out of the standing reports of the radars"""
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np

from openpilot.system.mapweb.road_map import KERB, RAIL, OwnRoad
from openpilot.system.mapweb.standing import Standing, straighten

V = 25.0


class Drive:
  """We drive straight on. things: (m along the road, m to the left), seen by the front radar from 10 to 60 m ahead"""
  def __init__(self, *things, v=V, vehicles=(), turn=0.0):
    self.things, self.v, self.vehicles, self.turn = things, v, vehicles, turn
    self.standing, self.t, self.x = Standing(), 100.0, 0.0

  def go(self, seconds):
    for _ in range(round(seconds * 20)):
      self.t, self.x = self.t + 0.05, self.x + self.v * 0.05
      still = [round(10 * q) for x, y in self.things if 5.0 < x - self.x < 60.0 for q in (x - self.x, y)]
      cars = [Obj(x=x if v else x - self.x, y=y, ahead=v, left=0.0, length=4.4, sure=True, sources=3) for x, y, v in self.vehicles]
      self.out = self.standing.update(Obj(still=still, vehicles=cars), self.t, self.v, self.turn, self.t)
    return self

  def rails(self):
    return [[self.standing.ours(r[i], r[i + 1]) for i in range(0, len(r), 2)] for r in self.out["rails"]]

  def single(self):
    return [self.standing.ours(*p) for p in self.out["things"]]


def rail(y, begin=0, end=400, every=4):
  return [(float(x), y) for x in range(begin, end, every)]


class TestStanding(unittest.TestCase):
  def test_a_rail_goes_on_beside_and_behind_us(self):
    line, = Drive(*rail(6.0)).go(6).rails()
    self.assertLess(line[0][0], -40.0)
    self.assertGreater(line[-1][0], 45.0)
    self.assertLess(max(abs(y - 6.0) for _, y in line), 0.4)
    self.assertEqual(len(line), 2)  # a straight one needs no more points

  def test_two_rails_and_not_every_post_shines(self):
    lines = Drive(*rail(5.0, every=8), *rail(-9.0, every=12)).go(6).rails()
    self.assertEqual(sorted(round(r[0][1]) for r in lines), [-9, 5])

  def test_single_things(self):
    drive = Drive((100.0, 6.0), (100.0, 0.5)).go(2.5)
    (x, y), = drive.single()  # the one in our lane may be a sign above the road
    self.assertAlmostEqual(x, 100.0 - drive.x, delta=0.6)
    self.assertAlmostEqual(y, 6.0, delta=0.4)
    self.assertEqual(Drive((100.0, 6.0), vehicles=[(100.0, 6.0, 0.0)]).go(2.5).single(), [])  # a parked car has its own picture

  def test_on_the_road_or_above_it(self):
    """A sign is lost before we are near. What is not stands on the road, whatever it is"""
    def ends(near):
      drive, seen = Drive((150.0, 0.5)), []
      for _ in range(110):
        drive.things = ((150.0, 0.5),) if 150.0 - drive.x - 1.25 > near else ()
        seen += drive.go(0.05).single()
      return seen
    self.assertEqual(ends(27.0), [])
    seen = ends(5.0)
    self.assertGreater(len(seen), 3)
    self.assertLess(max(x for x, _ in seen), 23.0)

  def test_where_others_drive_nothing_stands(self):
    self.assertEqual(Drive(*rail(3.5), vehicles=[(x, 3.5, V) for x in range(10, 62, 4)]).go(4).rails(), [])

  def test_in_town_nothing_is_joined(self):
    """Between two parked cars there may be an alley"""
    drive = Drive(*rail(6.0, every=6), (100.0, 0.5), v=8.0).go(8)
    self.assertEqual(drive.out["rails"], [])
    self.assertGreater(len(drive.single()), 8)
    self.assertLess(max(abs(y - 6.0) for _, y in drive.single()), 0.5)  # and what may be a sign above our lane is not there
    drive.v = 0.0
    self.assertGreater(len(drive.go(5).single()), 8)  # also while we stand
    drive.v = V
    self.assertEqual(len(drive.go(3).rails()), 1)

  def test_forgotten_after_a_gap(self):
    drive = Drive(*rail(6.0)).go(4)
    drive.t += 1.0
    drive.things = ()
    self.assertEqual(drive.go(0.05).out["rails"], [])

  def test_the_radars_are_gone(self):
    drive = Drive(*rail(6.0)).go(4)
    self.assertEqual(len(drive.standing.update(None, None, V, 0.0, drive.t + 0.05)["rails"]), 1)

  def test_straighten(self):
    self.assertEqual(straighten([(0, 0), (5, 0.05), (10, 0)]), [(0, 0), (10, 0)])
    self.assertEqual(len(straighten([(0, 0), (5, 2.0), (10, 0)])), 3)

  def test_never_on_the_road_that_is_drawn(self):
    own = OwnRoad(3.5, 1.5)
    self.assertEqual(own.beyond([(5.0, 2.0)]), [(5.0, 2.0)])  # no map
    half = 5.5
    roads = Obj(spans=[(0, 3)], half=np.full(3, half), kinds=[(3, 1, True)])
    own.roads = roads
    own.lay(roads, np.array([[-100.0, 0.0], [0.0, 0.0], [100.0, 0.0]]))
    points = own.beyond([(5.0, 7.0), (5.0, 5.0), (5.0, -4.0), (5.0, 0.5)])
    for got, want in zip(points, (7.0, half + RAIL, -half - RAIL), strict=True):  # the last one is left out
      self.assertAlmostEqual(got[1], want)
      self.assertAlmostEqual(got[0], 5.0)
    self.assertGreater(KERB, 0)
    self.assertTrue(math.isfinite(points[0][0]))

  def test_the_page_draws_it(self):
    page = (Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/tesla.html").read_text()
    for part in ("m.beside", "function fence(", "護欄與路邊物"):
      self.assertIn(part, page)


if __name__ == "__main__":
  unittest.main()
