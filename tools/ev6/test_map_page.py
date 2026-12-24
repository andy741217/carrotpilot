"""Offline tests for the full-screen map page's tiles and geometry."""
import functools
import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import capnp
import numpy as np

ONROAD = Path(__file__).resolve().parents[2] / "openpilot/selfdrive/ui/mici/onroad"


def load(name):
  spec = importlib.util.spec_from_file_location(name, ONROAD / f"{name}.py")
  module = importlib.util.module_from_spec(spec)
  sys.modules[name] = module
  spec.loader.exec_module(module)
  return module


tiles, scene = load("map_tiles"), load("map_scene")
LAT, LON = 25.03, 121.55
DEGREE = math.radians(1) * tiles.EARTH

WAY = """
struct Way { name @0 :Text; ref @1 :Text; maxSpeed @2 :Float64; minLat @3 :Float64; minLon @4 :Float64; maxLat @5 :Float64;
  maxLon @6 :Float64; nodes @7 :List(Coordinates); lanes @8 :UInt8; advisorySpeed @9 :Float64; hazard @10 :Text; oneWay @11 :Bool;
  maxSpeedForward @12 :Float64; maxSpeedBackward @13 :Float64; %s }
struct Coordinates { latitude @0 :Float64; longitude @1 :Float64; }
struct Offline { minLat @0 :Float64; minLon @1 :Float64; maxLat @2 :Float64; maxLon @3 :Float64; ways @4 :List(Way); overlap @5 :Float64; }
"""
NEWER = "id @14 :Int64; highwayClass @15 :UInt16; a @16 :Text; b @17 :Text; c @18 :Text;"


def point(east, north):
  return LAT + north / DEGREE, LON + east / (DEGREE * math.cos(math.radians(LAT)))


@functools.cache  # capnp aborts when an id is loaded again
def schema(extra):
  capnp.remove_import_hook()
  with tempfile.TemporaryDirectory() as folder:
    path = Path(folder) / "tile.capnp"
    path.write_text(f"@0x{'b' if extra else 'a'}123456789abcdef;" + WAY % extra)
    return capnp.load(str(path))


def write_tile(root, extra, ways):
  message = schema(extra).Offline.new_message(num_first_segment_words=32)  # forces several segments, like mapd's writer
  records = message.init("ways", len(ways))
  for record, (lanes, kind, nodes) in zip(records, ways, strict=True):
    nodes = [point(*n) for n in nodes]
    record.minLat, record.maxLat = min(n[0] for n in nodes), max(n[0] for n in nodes)
    record.minLon, record.maxLon = min(n[1] for n in nodes), max(n[1] for n in nodes)
    record.name, record.lanes, record.oneWay = "忠孝東路", lanes, True
    if extra:
      record.highwayClass = kind
    for target, node in zip(record.init("nodes", len(nodes)), nodes, strict=True):
      target.latitude, target.longitude = node
  path = tiles.tile_path(root, LAT, LON)
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(message.to_bytes_packed())


def gps(**kwargs):
  return Obj(**({"hasFix": True, "latitude": LAT, "longitude": LON, "bearingDeg": 0.0, "horizontalAccuracy": 2.0,
                 "bearingAccuracyDeg": 2.0, "speed": 0.0} | kwargs))


def track(source, number, d, y, v):
  return Obj(radarSource=source, trackId=number, dRel=d, yRel=y, vRel=v, trackState=0)


class TestTiles(unittest.TestCase):
  def test_path(self):
    # names as listed on the device
    self.assertEqual(tiles.tile_path(Path("/o"), 24.1, 120.3), Path("/o/24/120/24.000000_120.250000_24.250000_120.500000"))
    self.assertEqual(tiles.tile_path(Path("/o"), 22.9, 121.9), Path("/o/22/120/22.750000_121.750000_23.000000_122.000000"))

  def test_both_formats(self):
    ways = [(4, 5, [(0, -100), (0, 100)]), (0, 5, [(-50, 20), (50, 20)]), (2, 7, [(5000, 0), (5100, 0)])]
    # one way without a lane count
    for extra, unknown, shoulder in (("", 1, tiles.MINOR_SHOULDER), (NEWER, 2, tiles.SHOULDER)):
      with tempfile.TemporaryDirectory() as root:
        write_tile(Path(root), extra, ways)
        loader = tiles.RoadLoader(Path(root))
        loader.load(LAT, LON)
        self.assertEqual(loader.status, "OK")
        self.assertEqual(len(loader.roads.spans), 2)  # the third road is out of range
        a, _ = loader.roads.spans[0]
        self.assertAlmostEqual(loader.roads.half[a], 4 * tiles.LANE / 2 + shoulder)
        np.testing.assert_allclose(loader.roads.center[a], (0, -100 - tiles.OVERLAP), atol=0.01)
        a, _ = loader.roads.spans[1]
        self.assertAlmostEqual(loader.roads.half[a], unknown * tiles.LANE / 2 + shoulder)

  def test_median_is_closed(self):
    def edges(gap, second):
      with tempfile.TemporaryDirectory() as root:
        write_tile(Path(root), NEWER, [(2, 5, [(0, -100), (0, 100)]), (2, 5, second(gap))])
        loader = tiles.RoadLoader(Path(root))
        loader.load(LAT, LON)
      (a, b), (c, d) = loader.roads.spans
      return loader.roads.left[a:b, 0].min(), loader.roads.left[c:d, 0].max()
    half = 2 * tiles.LANE / 2 + tiles.SHOULDER
    # northbound at 0, southbound 14 m to its left: both surfaces reach past the middle
    north, south = edges(14, lambda x: [(-x, 100), (-x, -100)])
    self.assertLess(north, -7)
    self.assertGreater(south, -7)
    # too far apart, or running the same way: untouched
    self.assertAlmostEqual(edges(40, lambda x: [(-x, 100), (-x, -100)])[0], -half, delta=0.05)
    self.assertAlmostEqual(edges(14, lambda x: [(-x, -100), (-x, 100)])[0], -half, delta=0.05)

  def test_missing_and_damaged(self):
    with tempfile.TemporaryDirectory() as root:
      loader = tiles.RoadLoader(Path(root))
      loader._work(LAT, LON)
      self.assertEqual((loader.status, loader.roads), ("NO TILE", None))
      path = tiles.tile_path(Path(root), LAT, LON)
      path.parent.mkdir(parents=True)
      path.write_bytes(b"\xff" * 200)
      loader = tiles.RoadLoader(Path(root))
      loader._work(LAT, LON)
      self.assertEqual((loader.status, loader.roads, loader._busy), ("ERROR", None, False))


class TestScene(unittest.TestCase):
  def place(self, east, heading=0.0, seconds=20, lanes=None):
    with tempfile.TemporaryDirectory() as root:
      write_tile(Path(root), "", [(2, 0, [(0, -100), (0, 100)])])
      loader = tiles.RoadLoader(Path(root))
      loader.load(LAT, LON)
    lat, lon = point(east, 0)
    pose = scene.road_pose(gps(latitude=lat, longitude=lon, bearingDeg=heading), 0)
    placer = scene.RoadPlacer()
    for _ in range(seconds * 20):
      frame = placer.place(loader.roads, pose, 0.05, lanes)
    a, b = frame.runs[0]
    return (frame.left[a:b] + frame.right[a:b]) / 2

  def test_orientation(self):
    # driving north, 2 m east of the road: the road runs ahead and lies to the left
    road = self.place(2.0)
    self.assertGreater(road[-1, 0], 90)
    self.assertGreater(road[:, 1].mean(), 0)
    # driving south at the same place it lies to the right
    self.assertLess(self.place(2.0, 180.0)[:, 1].mean(), 0)

  def test_eased_onto_road_but_never_far(self):
    self.assertLess(abs(self.place(8.0)[:, 1].mean()), 3.0)
    self.assertAlmostEqual(self.place(40.0)[:, 1].mean(), 40.0, delta=0.1)

  def test_lane_lines_lie_on_road(self):
    # 2 m left of the center line with a whole lane further left: the road has to reach it
    half = 2 * tiles.LANE / 2 + tiles.MINOR_SHOULDER
    self.assertAlmostEqual(self.place(-2.0)[:, 1].mean(), -2.0, delta=0.1)
    self.assertAlmostEqual(self.place(-2.0, lanes=(4.9, -1.6))[:, 1].mean(), 4.9 - half, delta=0.1)
    self.assertAlmostEqual(self.place(-1.0, lanes=(1.6, -1.6))[:, 1].mean(), -1.0, delta=0.1)

  def test_pose(self):
    self.assertIsNone(scene.road_pose(gps(horizontalAccuracy=40), 0))
    self.assertIsNone(scene.road_pose(gps(bearingAccuracyDeg=90), 0))
    self.assertIsNone(scene.road_pose(gps(hasFix=False), 0))
    lat, lon, _ = scene.road_pose(gps(speed=20.0), 0.1)
    self.assertAlmostEqual((lat - LAT) * DEGREE, 2.0, places=3)
    self.assertAlmostEqual(lon, LON)

  def test_projection(self):
    camera = scene.Camera(72, 0, 464, 240)
    near, far, left = camera.project([0, 50, 0], [0, 0, 3])
    self.assertLess(far[1], near[1])
    self.assertLess(left[0], near[0])
    self.assertTrue(np.isfinite(camera.project([scene.BEHIND], [0])).all())

  def test_vehicles(self):
    f = scene.VehicleFilter()

    def watch(points, start, v_ego=10.0, seconds=1.0, leads=(), turn=0.0):
      for i in range(round(seconds * 20) + 1):
        out = f.update(points, leads, v_ego, 0.0, start + i / 20, turn)
      return out
    rail = track("frontRadar", 1, 20, 6, -10)       # stationary
    car = track("frontRadar", 2, 30, 0, -2)
    same = track("corner180", 2, 31, 0.5, -2)       # same car, same number, other radar
    oncoming = track("frontRadar", 3, 40, 8, -25)
    vehicles, returns = watch([rail, car, same, oncoming], 1.0)
    self.assertEqual([(v.kind, v.oncoming) for v in vehicles], [("front", True), ("front", False)])
    self.assertEqual(len(returns), 1)
    # a car that stops stays a car, also in a queue
    vehicles, _ = f.update([track("frontRadar", 2, 12, 0, 0)], [], 0.0, 0.0, 2.5)
    self.assertEqual(len(vehicles), 1)
    # a number that comes back later has to move again
    vehicles, returns = f.update([track("frontRadar", 2, 12, 0, 0)], [], 0.0, 0.0, 9.0)
    self.assertEqual((len(vehicles), len(returns)), (0, 1))
    # side-lane tracks behind are cars even when everyone stands still
    vehicles, _ = f.update([track("corner430", 2000, -20, 3.5, 0), track("corner430", 2001, -6, -3.5, 0)], [], 0.0, 0.0, 9.05)
    self.assertEqual([(v.d, v.lat) for v in vehicles], [(-6, -3.5), (-20, 3.5)])
    # with the object list present the fused tracks would only double its cars, and what never moved is not a car
    vehicles, returns = watch([track("corner430", 2000, -8, 3.5, 0), track("corner430", 2100, -10, 3.4, 1), track("corner430", 2101, -12, 0, -8)], 20.0, 8.0)
    self.assertEqual(([v.d for v in vehicles], len(returns)), ([-10], 1))
    # the front radar guesses for too long
    car = track("frontRadar", 40, 30, 0, 0)
    car.trackState = 4
    watch([car], 30.0)
    for guesses, seen in ((5, 1), (6, 0)):
      car.trackState = 4 | guesses << 3
      self.assertEqual(len(f.update([car], [], 10.0, 0.0, 31.0)[0]), seen)
    # the slot goes on to something that stands still
    car.trackState, car.vRel = 3 | 1 << 7, -10
    vehicles, returns = watch([car], 31.1)
    self.assertEqual((len(vehicles), len(returns)), (0, 1))
    # parked cars seem to move while we turn
    vehicles, returns = watch([track("corner180", 1000, 8, 6, -6.0)], 40.0, 8.0, turn=0.33)
    self.assertEqual((len(vehicles), len(returns)), (0, 1))
    # a lead is always a car and is not doubled by its track
    vehicles, _ = watch([track("frontRadar", 5, 12, 0, 5)], 50.0, 0.0, 2.0, [(11.5, 0.1)])
    self.assertEqual([v.kind for v in vehicles], ["lead"])

  def test_curve(self):
    d, lat = scene.clip_curve([0, 10, 50, 150], [1, 1, 1, 1], 1.5, 100)
    self.assertEqual((d[0], d[-1]), (0, 100))
    self.assertTrue((lat == -1).all())
    self.assertIsNone(scene.clip_curve([], [], 1.5, 100))
    self.assertIsNone(scene.clip_curve([0, 0, 0], [0, 0, 0], 1.5, 100))


class TestHeadings(unittest.TestCase):
  """Everyone drives round the same left-hand circle of 20 m, or straight on."""
  R = 20.0

  def drive(self, places, seconds=4.0, v=5.0, radius=None, stop=None):
    headings, out = scene.Headings(), None
    for i in range(int(seconds * 20)):
      out = headings.update([scene.Vehicle(d, lat, "front", on) for d, lat, on in places(i * 0.05)], v, v / radius if radius else 0.0, i * 0.05)
    return [math.degrees(a) for a in out]

  def on_circle(self, arc):
    """A car that is `arc` radians ahead of our rear axle on the circle, as (d, lat)."""
    return self.R * math.sin(arc) - scene.Headings.AXLE - scene.CAR_LENGTH / 2, self.R * (1 - math.cos(arc))

  def test_round_the_bend(self):
    arcs = (0.8, -0.8)
    got = self.drive(lambda t: [(*self.on_circle(arc), False) for arc in arcs], radius=self.R)
    for arc, angle in zip(arcs, got, strict=True):
      self.assertAlmostEqual(angle, math.degrees(arc), delta=11)  # its way of the last metres lags a little

  def test_straight_road(self):
    got = self.drive(lambda t: [(20.0, 3.5 + 0.3 * math.sin(9 * t), False), (100 - 12 * t, 3.5, True), (-15.0, -3.5, False)])
    for angle in got:
      self.assertLess(abs(angle), 5)  # degrees, with a radar that sways 0.3 m

  def test_new_car_follows_our_way_and_the_path(self):
    headings = scene.Headings()
    for i in range(80):
      headings.update([], 5.0, 5.0 / self.R, i * 0.05)
    d = np.arange(0.0, 40.0)
    path = d, 60.0 - np.sqrt(60.0 ** 2 - d ** 2)
    ahead = scene.Vehicle(20.0, 4.3, "front", False)
    behind = scene.Vehicle(*self.on_circle(-0.6), "corner", False)
    a, b = headings.update([ahead, behind], 5.0, 5.0 / self.R, 4.0, path)
    self.assertAlmostEqual(math.degrees(a), 22, delta=4)
    self.assertAlmostEqual(math.degrees(b), -34, delta=4)
    short = tuple(c[:12] for c in path)
    self.assertEqual(scene.Headings().update([ahead._replace(d=5.0)], 5.0, 0.0, 0.0, short), [0.0])

  def test_waiting_car_keeps_its_direction(self):
    # it drives 2 s, then stands on the left while the radar jitters
    got = self.drive(lambda t: [(10 + 5 * min(t, 2.0) + 0.1 * math.sin(40 * t), 4 + 5 * min(t, 2.0), False)], v=0.0)
    self.assertAlmostEqual(got[0], 45, delta=4)

  def test_another_radar_does_not_turn_the_car(self):
    got = self.drive(lambda t: [(20.0, 3.5 if t < 3.8 else 1.7, False)])
    self.assertLess(abs(got[0]), 3)


if __name__ == "__main__":
  unittest.main()
