"""The road of the vision page without a map: from edge to edge as the car sees it, with memory, and up to the guard rails"""
import re
import unittest
from itertools import pairwise
from pathlib import Path

import numpy as np

from openpilot.system.mapweb.seen_road import AT, RAIL, SeenRoad, way

X = [0.0, 10.0, 30.0, 60.0, 120.0]


def edges(left, right):
  """m to the left of us. The model has them to the right"""
  return [(X, [-left] * 5), (X, [-right] * 5)]


class TestSeenRoad(unittest.TestCase):
  def run_(self, road, seconds, pair, stds=(0.3, 0.3), rails=(), v=25.0, turn=0.0):
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      out = road.update(pair, pair and stds, rails, v, turn, self.t, 1.5)
    return None if out is None else [dict(zip(AT, e, strict=True)) for e in out["edges"]]

  def setUp(self):
    self.t = 10.0

  def test_nothing_seen_no_road(self):
    self.assertIsNone(self.run_(SeenRoad(), 1, None))
    self.assertIsNone(self.run_(SeenRoad(), 1, edges(6, -6), stds=(3.0, 3.0)))

  def test_both_edges_at_once(self):
    left, right = self.run_(SeenRoad(), 0.05, edges(6.0, -9.0))
    self.assertEqual({left[q] for q in AT}, {6.0})
    self.assertEqual({right[q] for q in AT}, {-9.0})

  def test_what_was_seen_ahead_is_behind_us_later(self):
    road = SeenRoad()
    self.run_(road, 2, edges(6.0, -9.0))
    left, _ = self.run_(road, 1, edges(4.0, -9.0))  # 25 m on
    self.assertAlmostEqual(left[0.0], 4.0, delta=0.8)  # evened out with what is behind us
    self.assertGreater(left[-39.0], 5.5)
    left, right = self.run_(road, 1, None)  # a moment without a picture
    self.assertAlmostEqual(left[0.0], 4.0, delta=0.8)  # evened out with what is behind us
    self.assertAlmostEqual(right[0.0], -9.0, delta=0.2)

  def test_one_bad_picture(self):
    road = SeenRoad()
    self.run_(road, 2, edges(6.0, -6.0))
    left, _ = self.run_(road, 0.05, edges(12.0, -6.0))
    self.assertLess(left[30.0], 6.8)

  def test_ends_at_the_rail(self):
    rail = [[(-40.0, 7.0), (60.0, 7.0)], [(-40.0, -5.0), (60.0, -5.0)], [(-40.0, -20.0), (60.0, -20.0)]]
    left, right = self.run_(SeenRoad(), 4, edges(6.0, -8.0), rails=rail)
    self.assertAlmostEqual(left[-15.0], 7.0 - RAIL, delta=0.1)
    self.assertAlmostEqual(right[-15.0], -5.0 + RAIL, delta=0.1)
    left, _ = self.run_(SeenRoad(), 4, edges(6.0, -8.0), rails=[[(-40.0, 11.0), (60.0, 11.0)]])  # one that stands far off is another road's
    self.assertAlmostEqual(left[0.0], 6.0, delta=0.1)

  def test_we_turn(self):
    left, _ = self.run_(SeenRoad(), 0.05, edges(6.0, -6.0))
    road = SeenRoad()
    self.run_(road, 0.05, edges(6.0, -6.0), v=0.0)
    left, _ = self.run_(road, 0.1, None, v=0.0, turn=0.5)  # to the left: what is ahead goes to the right
    self.assertLess(left[30.0], 6.0 - 0.05 * 30)

  def test_the_way_ahead(self):
    x, y = way([0.0, 20.0, 60.0], [0.0, 0.0, 0.0], 1.5)
    self.assertEqual((x[0], x[1], y[0]), (0.0, 3.0, 0.0))
    self.assertLessEqual(x[-1], 58.5)
    self.assertIsNone(way([], [], 1.5))
    self.assertIsNone(way([0.0, np.nan], [0.0, 0.0], 1.5))
    self.assertIsNone(way([0.0, 1.0], [0.0, 0.0], 1.5))  # we stand

  def test_in_the_feed_only_when_switched_on(self):
    import json
    import tempfile
    from types import SimpleNamespace as Obj

    from test_mapweb import Sm, car_state, server
    curve = lambda y: Obj(x=X, y=[y] * 5)
    model = Obj(roadEdges=[curve(-6.0), curve(8.0)], roadEdgeStds=[0.3, 0.3], position=curve(0.0), laneLines=[], laneLineProbs=[])
    for on in (False, True):
      with tempfile.TemporaryDirectory() as root:
        snapshot = server.Snapshot(root, 1.52, True)
        snapshot.params = Obj(get_bool=lambda key, on=on: on)
        out = json.loads(snapshot.update(Sm(carState=car_state(), modelV2=model), 10.0))
      if on:
        self.assertEqual((out["seen"]["edges"][0][20], out["seen"]["edges"][1][20], out["notes"]), (6.0, -8.0, ["RADAR OFF"]))
        self.assertGreater(len(out["path"][0]), 10)
      else:  # as it was before: the roads of the map, and here there is none
        self.assertNotIn("seen", out)
        self.assertNotIn("driven", out)
        self.assertIn("NO GPS", out["notes"])

  def test_where_something_drives_there_is_a_road(self):
    """The rule of the driver, 2027-01-02"""
    import math
    import random

    from openpilot.system.mapweb.seen_road import HALF, MIDDLE, Driven
    from openpilot.system.mapweb.standing import Standing
    ground, driven, road, rng = Standing(), Driven(), SeenRoad(), random.Random(1)
    # [m ahead, to the left, speed, angle]: a slip road, the other half, across us, in our lane, far ahead
    cars = {1: [20.0, -9.0, 24.0, -0.1], 2: [90.0, 14.0, 25.0, math.pi], 3: [60.0, 40.0, 12.0, -math.pi / 2], 4: [30.0, 0.0, 25.0, 0.0],
            5: [110.0, -3.0, 25.0, 0.0]}
    for i in range(80):
      self.t += 0.05
      ground.update(None, None, 25.0, 0.02, self.t)
      seen = road.update(edges(6.0, -6.0), (0.3, 0.3), (), 25.0, 0.02, self.t, 1.5)
      for q in cars.values():
        q[0], q[1] = q[0] + (q[2] * math.cos(q[3]) - 25.0) * 0.05, q[1] + q[2] * math.sin(q[3]) * 0.05
        q[0], q[1], q[3] = q[0] + 0.001 * q[1], q[1] - 0.001 * (q[0] + 3.75), q[3] - 0.001  # we turn a little
      if i == 40:
        cars[5][0] -= 25.0  # the number goes over to another one
      out = driven.update([(n, q[0], q[1] + rng.gauss(0, 0.2), q[3]) for n, q in cars.items()], ground, seen, (), self.t)
      for number, (d, lat, *_) in cars.items():
        x, found = d + MIDDLE, abs(lat) < 6.0 - 0.9 and -42 < d < 90
        for laid in out["ways"]:
          places = [(*ground.ours(*laid[k:k + 2]), *laid[k + 2:k + 4]) for k in range(0, len(laid), 4)]
          for (x0, y0, l0, r0), (x1, y1, l1, r1) in pairwise(places):
            long = math.hypot(x1 - x0, y1 - y0) or 1e-6
            along, left = ((x - x0) * (x1 - x0) + (lat - y0) * (y1 - y0)) / long, ((x1 - x0) * (lat - y0) - (y1 - y0) * (x - x0)) / long
            found |= 0 <= along <= long and -max(r0, r1) + 0.8 < left < max(l0, l1) - 0.8
        self.assertTrue(found or not -60 < x < 120, (i, number, x, lat))
    self.assertGreaterEqual(min(laid[k] for laid in out["ways"] for k in range(2, len(laid), 4)), HALF)

  def test_a_gap_to_our_road_is_road_too_but_not_over_a_rail(self):
    from openpilot.system.mapweb.seen_road import HALF, Driven
    from openpilot.system.mapweb.standing import Standing
    for rails, joined in (((), True), ([[(-40.0, -7.0), (90.0, -7.0)]], False)):
      ground = Standing()
      ground.update(None, None, 25.0, 0.0, 10.0)
      seen = SeenRoad().update(edges(6.0, -6.0), (0.3, 0.3), (), 25.0, 0.0, 10.0, 1.5)
      laid, = Driven().update([(1, 20.0, -9.0, 0.0), (2, 20.0, 1.0, 0.0)], ground, seen, rails, 10.0)["ways"]  # none for the one on our road
      self.assertEqual(laid[2] > HALF, joined)
      self.assertEqual(laid[3], HALF)

  def test_the_page(self):
    page = (Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/tesla.html").read_text()
    self.assertIn("m.seen", page)
    names = re.findall(r"^\s*(?:async )?function (\w+)\(", page, re.M)
    self.assertEqual(len(names), len(set(names)))  # the later one of two with the same name takes its place: no way ahead was drawn for a day


if __name__ == "__main__":
  unittest.main()
