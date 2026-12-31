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


class Cut:
  """A tile of [(lat / lon nodes, lanes, class, one way)]"""
  def __init__(self, ways):
    self.ways = ways

  def near(self, *_):
    return self.ways


NORTH, CROSS = [(0, -200), (0, 200)], [(-200, 0), (200, 0)]


class TestRoadMap(unittest.TestCase):
  def test_lines(self):
    looks = sorted({m[0] for m in markings(roads((4, 5, False, NORTH)), LANE)})
    self.assertEqual(looks, [DASHED, EDGE, road_map.YELLOW])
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
        own.update(r, place(east, -100), 0.05, 0.0, ((3.3, False), (-3.3, False)))
      self.assertAlmostEqual(own.shift, -east, delta=0.1)

  def test_all_vehicles_on_the_road(self):
    own, r = OwnRoad(LANE, 1.5), roads((2, 5, True, NORTH), (2, 5, False, CROSS))
    own.update(r, place(LANE / 2, -100), 0.05)
    wild = [(d, lat) for d in (-40, -9, 0, 14, 45, 90, 140) for lat in (-30, -8, -3.3, 0.2, 3.3, 8, 30)]
    out = own.place([(*v, False, 0.0) for v in wild])
    for (d, lat), before in zip(out, wild, strict=True):
      along, across = -100 + 1.5 + road_map.VEHICLE + d, lat - LANE / 2
      self.assertTrue(abs(across) <= LANE - road_map.KERB + 0.01 or abs(along) <= LANE - road_map.KERB + 0.01, (before, d, lat))
    self.assertEqual(out[3 * 7 + 3], (14, 0.2))  # who is on it stays where he is

  def test_dashes_stay_when_the_map_is_gathered_again(self):
    def dashes(marks, move):
      return sorted(((float(m[2]) + move) % road_map.PERIOD, m[1]) for m in marks if m[0] == DASHED)
    first = markings(roads((4, 5, False, NORTH)), LANE)
    for on in (3.0, 47.0):  # so many m further on
      later = markings(roads((4, 5, False, [(0, -200 - on), (0, 200 - on)])), LANE)
      kept = road_map.keep_dashes(later, (0.0, -on), first)
      for (y, x), (z, w) in zip(dashes(kept, on), dashes(first, 0.0), strict=True):
        self.assertAlmostEqual(x, w, places=1)
        self.assertLess(min(abs(y - z), 10 - abs(y - z)), 0.1)
      self.assertEqual([m[0] for m in kept], [m[0] for m in later])

  def test_lanes_are_counted_by_what_the_car_sees(self):
    count = road_map.LaneCount(LANE, tiles.half_width)
    double, white = ("double", True), ("dashed", False)
    # one lane each way with a narrow shoulder: what is beside the line is no lane
    self.assertEqual(count.look((1.6, -1.5), (5.7, -2.8), (double, ("solid", False)), (None, None), False), 2)
    self.assertEqual(count.look((1.6, -1.6), (8.8, -6.3), (double, white), (None, None), False), 4)
    self.assertEqual(count.look((1.6, -1.6), (12.0, -2.5), (white, ("solid", False)), (None, None), False), 4)
    self.assertEqual(count.look((1.6, -1.6), (2.4, -9.0), (("solid", True), white), (None, None), True), 3)
    self.assertIsNone(count.look((1.6, None), (5.7, -2.8), (double, None), (None, None), False))
    self.assertIsNone(count.look((1.6, -1.6), (5.7, -2.8), (None, None), (None, None), False))
    r = roads((2, 5, False, NORTH), (2, 9, False, CROSS))
    solid = ("solid", False)
    self.assertEqual(count.look((1.6, -1.5), (6.6, -5.0), (double, solid), (4.7, None), False), 2)  # a wide shoulder
    self.assertEqual(count.look((1.6, -1.5), (6.6, -5.0), (double, white), (4.7, None), False), 4)
    self.assertEqual(count.look((1.6, -1.7), (8.0, -6.0), (double, solid), (4.8, -4.7), False), 4)  # solid before a junction, but the lane has its other line
    seen = (1.6, -1.6), (8.8, -6.3), (double, white), (4.8, -4.8)
    self.assertEqual(count.look((1.6, -1.6), (5.7, -6.0), (double, white), (4.8, -3.5), False), 4)  # 7.6 m on our side
    self.assertEqual(count.look((1.6, -1.6), (5.7, -5.4), (double, white), (4.8, -3.5), False), 2)  # a strip for scooters
    for _ in range(20):
      self.assertIs(count.update(r, 0, seen, 0.05), r)  # not at once
    for _ in range(60):
      wide = count.update(r, 0, seen, 0.05)
    self.assertEqual([k[0] for k in wide.kinds], [4, 2])  # only the road that we are on
    self.assertAlmostEqual(np.hypot(*(wide.left[0] - wide.right[0])), 2 * float(r.half[0]) + 2 * LANE + tiles.PARTED + 0.0)
    np.testing.assert_array_equal(wide.center, r.center)  # the map says where it runs
    self.assertIs(count.update(r, 0, None, 0.05), wide)  # and it stays while nothing is seen
    again = roads((2, 5, False, NORTH))
    self.assertEqual(count.update(again, 0, None, 0.05).kinds[0][0], 4)  # also when the map is gathered again
    count.update(r, 0, None, 0.05)
    self.assertEqual(count.update(r, 1, None, 0.05).kinds[0][0], 4)  # past a junction
    self.assertEqual(count.update(r, 1, None, 1.0).kinds, r.kinds)  # another road

  def test_lanes_by_the_width_of_the_road(self):
    """4 m: only lines at the sides. 6 m: a lane each way with shoulders. 8 m in one direction: two lanes and a shoulder, 0.9 m from the others. 10 m: three"""
    look = road_map.LaneCount(LANE, tiles.half_width).look
    none, solid, double = (None, None), ("solid", False), ("double", True)
    self.assertEqual(look([None, None], [2.0, -2.0], none, none, False), 1)
    self.assertEqual(look([1.6, -1.6], [4.6, -4.4], (double, solid), none, False), 2)
    self.assertEqual(look([1.6, -1.6], [9.5, -6.4], (double, solid), none, False), 4)
    self.assertEqual(look([1.6, -1.6], [11.5, -8.5], (double, solid), none, False), 6)
    self.assertEqual([look([1.6, -1.6], [2.0, 2.0 - w], (double, solid), none, True) for w in (5.0, 8.0, 10.0, 11.5)], [1, 2, 3, 3])
    self.assertEqual([round(2 * tiles.half_width(*k), 1) for k in ((1, 12, False), (4, 5, False), (2, 5, True), (3, 5, True))], [4.0, 17.3, 10.0, 13.2])
    lines = {n: road_map.lines_across(n, 5, False, LANE) for n in (1, 2, 4)}
    self.assertEqual([k for k, _ in lines[1]], [EDGE, EDGE])
    self.assertEqual([k for k, _ in lines[2]], [MIDDLE, EDGE, EDGE])
    yellow = [at for k, at in lines[4] if k == road_map.YELLOW]
    self.assertAlmostEqual(yellow[1] - yellow[0], 0.9)
    for ours, (count, one_way) in ((2, (4, False)), (3, (3, True))):  # in the middle between its lines
      at = OwnRoad(LANE, 1.5).lanes(count, ours, one_way)
      sides = [a for _, a in road_map.lines_across(count, 5, one_way, LANE)]
      for x in at:
        self.assertAlmostEqual(min(abs(x + LANE / 2 - a) for a in sides), 0.0)
        self.assertAlmostEqual(min(abs(x - LANE / 2 - a) for a in sides), 0.0)

  def test_we_stay_in_our_lanes(self):
    """GPS wanders across the road and no line is seen: we never go to the other side or off the road"""
    for count, one_way, bearing in ((2, False, 0.0), (2, False, 180.0), (4, False, 0.0), (3, True, 0.0)):
      own, r = OwnRoad(LANE, 1.5), roads((count, 5, one_way, NORTH))
      sign, last = (1 if bearing == 0.0 else -1), None
      lanes = own.lanes(count, own.ours(count, one_way, sign < 0), one_way)
      for i in range(1000):
        east = 9.0 * math.sin(i / 150)
        own.update(r, place(east, -100, bearing), 0.05)
        here = -sign * east - own.shift  # m to the left of the middle of the road, as we drive
        self.assertTrue(min(lanes) - 1.2 < here < max(lanes) + 1.2, (count, i, here))
        self.assertLess(abs(here - (here if last is None else last)), 0.3)  # and nothing jumps
        last = here

  def test_we_drive_on_the_right(self):
    """A road in two halves: GPS puts us onto the half of the oncoming traffic, but we are on ours, and they on theirs"""
    south = [(-4.5, 200), (-4.5, -200)]
    r = roads((2, 5, True, [(4.5, -200), (4.5, 200)]), (2, 5, True, south))
    for east in (-6.0, -3.0, 0.0, 6.0):
      own = OwnRoad(LANE, 1.5)
      for _ in range(100):
        own.update(r, place(east, -100), 0.05, 0.0, ((6.6, True),), 1.7)
      self.assertEqual(own.own, 0)
      self.assertAlmostEqual(east + own.shift, 4.5 + LANE / 2, delta=0.1)  # the edge of the road is right beside us: the lane at the right
      x, _ = own.along([place(*q)[1::-1] for q in ((4.5, -150), (4.5, 150))], place(east, -100))
      self.assertGreater(x[-1], 80)
      for (_, lat), before in zip(own.place([(d, lat, True, 0.0) for d in (10, 40) for lat in (2.0, 6.6, 20.0)]), (2.0, 6.6, 20.0) * 2, strict=True):
        self.assertTrue(-9.6 < 4.5 + LANE / 2 - lat < -0.0, (before, lat))
    lines = markings(r, LANE)
    yellow = sorted(float(np.mean(m[1::2])) for m in lines if m[0] == road_map.YELLOW)
    np.testing.assert_allclose(yellow, (-0.45, 0.45), atol=0.05)
    self.assertEqual(sum(m[0] == EDGE for m in lines), 2)  # white only at the outer sides
    motorway = markings(roads((2, 1, True, [(4.5, -200), (4.5, 200)]), (2, 1, True, south)), LANE)
    self.assertEqual(sorted(m[0] for m in motorway), [DASHED] * 2 + [EDGE] * 2 + [road_map.YELLOW] * 2)

  def test_a_road_in_pieces_is_drawn_as_one(self):
    """The map cuts roads into pieces, here at a bend: no step in the lines, nothing painted twice, and the surface goes round with them"""
    self.assertEqual(road_map.LONGER, tiles.OVERLAP)
    whole = [(0.0, -150.0), (0.0, 0.0), (40.0, 140.0)]
    pieces = {"joined": [whole[:2], whole[1:]], "against": [whole[:2], whole[:0:-1]]}
    for kind, one_way in ((5, False), (7, False), (12, False), (5, True)):
      for name, parts in pieces.items():
        if one_way and name == "against":
          continue
        way = tiles.gather([Cut([(np.array([place(*q)[:2] for q in part]), 4, kind, one_way) for part in parts])], LAT, LON)
        one = tiles.gather([Cut([(np.array([place(*q)[:2] for q in whole]), 4, kind, one_way)])], LAT, LON)
        lines, expected = markings(way, LANE), markings(one, LANE)
        self.assertEqual(sorted(m[0] for m in lines), sorted(m[0] for m in expected), (kind, name))
        for m in lines:
          p = np.array(m[1:]).reshape(-1, 2)
          near = min(np.abs(np.array(q[1:]).reshape(-1, 2)[:, None] - p[None]).sum(axis=2).min(axis=0).max() for q in expected if q[0] == m[0])
          self.assertLess(near, 3.2)
          turn = road_map.direction(p)
          self.assertGreater((turn[1:] * turn[:-1]).sum(axis=1).min(), 0.99)
        own = OwnRoad(LANE, 1.5)
        (left, right), = road_map.surfaces(way, own.edges(way))
        width = np.hypot(*(left - right).T)
        self.assertLess(np.abs(width - 2 * way.half[0]).max(), 0.3)

  def test_roads_that_only_cross_stay_apart(self):
    cross = [((0, -100), (0, 0)), ((0, 0), (0, 100)), ((-100, 0), (0, 0)), ((0, 0), (100, 0))]
    way = tiles.gather([Cut([(np.array([place(*q)[:2] for q in part]), 4, 5, False) for part in cross])], LAT, LON)
    self.assertEqual(sorted(sorted(s[2]) for s in road_map.strands(way)), [[0, 1], [2, 3]])
    for _, *line in markings(way, LANE):
      p = np.array(line).reshape(-1, 2)
      self.assertGreater(np.abs(p).max(axis=1).min(), 4.0)  # none through the junction
    lanes = tiles.gather([Cut([(np.array([place(*q)[:2] for q in part]), n, 5, True) for part, n in zip(cross[:2], (3, 2), strict=True)])], LAT, LON)
    self.assertEqual(sorted(s[2] for s in road_map.strands(lanes)), [[0], [1]])  # another number of lanes
    ring = [[(0, 0), (30, 0), (30, 30)], [(30, 30), (0, 30), (0, 0)]]
    round_ = tiles.gather([Cut([(np.array([place(*q)[:2] for q in part]), 1, 9, True) for part in ring])], LAT, LON)
    self.assertEqual(sum(len(s[2]) for s in road_map.strands(round_)), 2)
    markings(round_, LANE)

  def test_painted_lines(self):
    """How the car sees the lines beside us tells the lane, and goes to the lines of the map there"""
    r = roads((4, 5, False, NORTH))
    lines = markings(r, LANE)
    for east, paint, x in ((LANE, (("double", True), ("dashed", False)), 0.5), (LANE, (("dashed", False), ("solid", False)), 1.5)):
      own = OwnRoad(LANE, 1.5)
      for _ in range(100):
        own.update(r, place(east, -50), 0.05, 0.0, paint=paint)
      x = x * LANE + tiles.PARTED / 2
      self.assertAlmostEqual(east + own.shift, x, delta=0.1)
      left, right = own.beside(lines)
      self.assertAlmostEqual(lines[left][1], x - LANE / 2, delta=0.1)
      self.assertAlmostEqual(lines[right][1], x + LANE / 2, delta=0.1)
    self.assertEqual(road_map.repaint(MIDDLE, ("double", False)), MIDDLE)  # towards the oncoming traffic it stays yellow
    self.assertEqual(road_map.repaint(MIDDLE, ("dashed", True)), road_map.SMALL)
    self.assertEqual(road_map.repaint(MIDDLE, ("dashed", False)), MIDDLE)  # these cannot both be true
    self.assertEqual(road_map.repaint(DASHED, ("double", True)), DASHED)
    self.assertEqual(road_map.repaint(DASHED, ("solid", False)), DASHED)  # between lanes that go the same way
    self.assertEqual(road_map.repaint(EDGE, ("solid", True)), EDGE)  # at the side

  def test_oncoming_stay_left_of_the_yellow_line(self):
    for bearing, east in ((0.0, LANE / 2), (180.0, -LANE / 2)):
      own, r = OwnRoad(LANE, 1.5), roads((2, 5, False, NORTH))
      own.update(r, place(east, 0, bearing), 0.05, 0.0)
      for _, lat in own.place([(20.0, lat, True, 0.0) for lat in (-9.0, -2.0, 0.0, 3.0, 9.0)]):
        self.assertGreaterEqual(lat, LANE / 2 + road_map.KERB - 0.01)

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
    self.assertEqual(own.place([(10.0, 20.0, True, 0.0), (10.0, -3.0, False, 0.0)]), [(10.0, road_map.WIDE), (10.0, -3.0)])
    own.update(roads(), place(0, 0), 0.05)
    self.assertEqual(own.place([(10.0, -20.0, False, 0.0)]), [(10.0, -road_map.WIDE)])


if __name__ == "__main__":
  unittest.main()
