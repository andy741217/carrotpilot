"""Offline tests for the road of the phone page: lines, our lane, the way ahead, and vehicles that stay on the road"""
import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np

from openpilot.system.mapweb import road_map
from openpilot.system.mapweb.road_map import DASHED, EDGE, MIDDLE, OwnRoad, markings

spec = importlib.util.spec_from_file_location("map_tiles", Path(__file__).resolve().parents[2] / "openpilot/selfdrive/ui/mici/onroad/map_tiles.py")
tiles = importlib.util.module_from_spec(spec)  # its package needs the screen of the C4
spec.loader.exec_module(tiles)
LAT, LON, LANE = 25.03, 121.55, tiles.LANE
DEGREE = math.radians(1) * 6378137.0


def place(east, north, bearing=0.0):
  return LAT + north / DEGREE, LON + east / (DEGREE * math.cos(math.radians(LAT))), math.radians(bearing)


def roads(*ways):
  """ways: (lanes, class, one way, [(east, north)])"""
  left, right, center, half, spans, kinds = [], [], [], [], [], []
  for lanes, kind, one_way, points in ways:
    p = road_map.spread(np.array(points, dtype=float), 5.0)
    w, h = road_map.direction(p), lanes * LANE / 2
    n = np.column_stack((-w[:, 1], w[:, 0])) * h
    spans.append((len(center), len(center) + len(p)))
    left.extend(p + n)
    right.extend(p - n)
    center.extend(p)
    half.extend([h] * len(p))
    kinds.append((lanes, kind, one_way))
  return tiles.Roads(LAT, LON, np.array(left), np.array(right), np.array(center), np.array(half), spans, kinds)


NORTH, CROSS = [(0, -200), (0, 200)], [(-200, 0), (200, 0)]


class TestRoadMap(unittest.TestCase):
  def test_lines(self):
    looks = sorted({m[0] for m in markings(roads((4, 5, False, NORTH)), LANE)})
    self.assertEqual(looks, [DASHED, EDGE, MIDDLE])
    for _, *line in markings(roads((4, 5, False, NORTH), (4, 5, False, CROSS)), LANE):
      p = np.array(line).reshape(-1, 2)
      self.assertFalse(np.any((abs(p) < LANE).all(axis=1)))  # none through the junction

  def test_straight_road_is_straight(self):
    own = OwnRoad(LANE, 1.5)
    x, y = own.update(roads((2, 5, False, NORTH)), place(LANE / 2, -100), 0.05)
    self.assertLess(max(map(abs, y)), 0.05)
    self.assertGreater(x[-1], 80)

  def test_turn_can_be_driven(self):
    """A corner becomes a bend that a car can drive, and leaves the way that we point"""
    own = OwnRoad(LANE, 1.5)
    x, y = own.along([place(*q)[1::-1] for q in ((0, -150), (0, 0), (150, 0))], place(4.7, -30))
    p = np.column_stack((x, y))
    way = np.unwrap(np.arctan2(*np.diff(p, axis=0).T[::-1]))
    self.assertLess(abs(way[0]), 0.05)
    self.assertAlmostEqual(way[-1], -math.pi / 2, delta=0.05)
    self.assertLess(np.abs(np.diff(way)).max(), road_map.PACE / road_map.TIGHTEST + 0.05)

  def test_vehicles_beside_us_tell_the_lane(self):
    """Of three lanes ours is the middle one if somebody drives on both sides, wherever GPS says that we are"""
    for east in (-4.0, 0.0, 4.0):
      own, r = OwnRoad(LANE, 1.5), roads((3, 1, True, NORTH))
      for _ in range(100):
        own.update(r, place(east, -100), 0.05, 0.0, (3.3, -3.3))
      self.assertAlmostEqual(own.shift, -east, delta=0.1)

  def test_all_vehicles_on_the_road(self):
    own, r = OwnRoad(LANE, 1.5), roads((2, 5, True, NORTH), (2, 5, False, CROSS))
    own.update(r, place(0, -100), 0.05)
    wild = [(d, lat) for d in (-40, -9, 0, 14, 45, 90, 140) for lat in (-30, -8, -3.3, 0.2, 3.3, 8, 30)]
    out = own.place(wild, 0.05)
    for (d, lat), before in zip(out, wild, strict=True):
      along, across = -100 + 1.5 + road_map.VEHICLE + d, lat
      self.assertTrue(abs(across) <= LANE - road_map.KERB + 0.01 or abs(along) <= LANE - road_map.KERB + 0.01, (before, d, lat))
    self.assertEqual(out[3 * 7 + 3], (14, 0.2))  # who is on it stays where he is

  def test_a_lane_that_the_map_does_not_know(self):
    own, r = OwnRoad(LANE, 1.5), roads((1, 9, True, NORTH))
    for _ in range(20):
      own.update(r, place(0, -100), 0.05)
      out = own.place([(-9.0, -3.3)], 0.05)
    self.assertEqual(out, [(-9.0, -3.3)])  # not drawn into us
    self.assertEqual(own.wider, {(0, -1): LANE})
    left, right = own.edges(r)[0]
    self.assertAlmostEqual(float(left[5, 0]), -LANE / 2, places=3)
    self.assertAlmostEqual(float(right[5, 0]), LANE * 1.5, places=3)
    own.update(roads((1, 9, True, NORTH)), place(0, -100), 0.05)
    self.assertEqual(own.wider, {})

  def test_street_lamps(self):
    own, r = OwnRoad(LANE, 1.5), roads((4, 5, False, NORTH), (4, 5, False, CROSS))
    lamps = np.array(road_map.street_lamps(r, own.edges(r)))
    self.assertGreater(len(lamps), 30)
    self.assertFalse(np.any(np.abs(lamps[:, :2]).min(axis=1) < 2 * LANE + 0.3))  # none on a road
    self.assertTrue(np.all((lamps[:, :2] * lamps[:, 2:]).sum(axis=1) < 0))  # all lean over theirs
    moved = r._replace(lat=LAT + 50 / DEGREE, center=r.center - (0, 50), left=r.left - (0, 50), right=r.right - (0, 50))
    again = np.array(road_map.street_lamps(moved, own.edges(moved))) + (0, 50, 0, 0)
    self.assertLess(np.abs(again[:, None, :2] - lamps[None, :, :2]).max(axis=2).min(axis=1).max(), 0.3)  # the same places from further on
    self.assertEqual(road_map.street_lamps(roads(), []), [])

  def test_without_a_map(self):
    own = OwnRoad(LANE, 1.5)
    self.assertEqual(own.place([(10.0, 20.0), (10.0, -3.0)], 0.05), [(10.0, road_map.WIDE), (10.0, -3.0)])
    own.update(roads(), place(0, 0), 0.05)
    self.assertEqual(own.place([(10.0, -20.0)], 0.05), [(10.0, -road_map.WIDE)])


if __name__ == "__main__":
  unittest.main()
