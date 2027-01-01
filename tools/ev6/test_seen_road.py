"""The road of the vision page without a map: from edge to edge as the car sees it, with memory, and up to the guard rails"""
import re
import unittest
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

  def test_in_the_feed_and_with_the_map_switched_on(self):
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
      self.assertEqual((out["seen"]["edges"][0][20], out["seen"]["edges"][1][20], out["notes"]), (6.0, -8.0, ["RADAR OFF"]))  # no map here: the same road
      self.assertGreater(len(out["path"][0]), 10)

  def test_the_page(self):
    page = (Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/tesla.html").read_text()
    self.assertIn("m.seen", page)
    names = re.findall(r"^\s*(?:async )?function (\w+)\(", page, re.M)
    self.assertEqual(len(names), len(set(names)))  # the later one of two with the same name takes its place: no way ahead was drawn for a day


if __name__ == "__main__":
  unittest.main()
