"""Offline tests for the routes from the map on the device. Those with the real engine run where pyvalhalla is installed."""
import hashlib
import io
import json
import tempfile
import unittest
import zipfile
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

import zstandard

from openpilot.selfdrive.navigation import navd, offline_map, offline_route
from openpilot.system.mapweb import server

STEPS = [{"distance": 100.0, "duration": 10.0, "geometry": {"coordinates": [[120.0, 23.0], [120.001, 23.0]]}, "maneuver": {"type": "depart"},
          "bannerInstructions": [{"distanceAlongGeometry": 100.0, "primary": {"text": "中正路", "type": "turn", "modifier": "left"}}]},
         {"distance": 100.0, "duration": 10.0, "geometry": {"coordinates": [[120.001, 23.0], [120.001, 23.001]]},
          "maneuver": {"type": "turn", "modifier": "left"},
          "bannerInstructions": [{"distanceAlongGeometry": 100.0, "primary": {"text": "目的地在右侧。", "type": "arrive", "modifier": "right"}}]}]
ANSWER = {"routes": [{"distance": 200.0, "legs": [{"steps": STEPS}]}]}


class Folder(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))

  def fill(self):
    (self.root / offline_route.ENGINE).mkdir()
    (self.root / offline_route.TILES).write_bytes(b"x")
    (self.root / offline_route.MANIFEST).write_text("{}")


class TestRouter(Folder):
  def test_only_when_switched_on_and_there(self):
    self.assertFalse(offline_route.enabled({offline_route.PARAM: True}, self.root))
    self.fill()
    self.assertTrue(offline_route.enabled({offline_route.PARAM: True}, self.root))
    self.assertFalse(offline_route.enabled({offline_route.PARAM: False}, self.root))
    self.assertFalse(offline_route.enabled({}, self.root))
    self.assertFalse(offline_route.enabled(mock.Mock(get=mock.Mock(side_effect=KeyError)), self.root))

  def test_the_heading_is_dropped_when_no_street_fits(self):
    router, asked = offline_route.OfflineRouter(self.root), []

    def route(question):
      asked.append(json.loads(question)["locations"][0])
      if "heading" in asked[-1]:
        raise RuntimeError("No suitable edges near location")
      return json.dumps(ANSWER)
    router._open = lambda: Obj(route=route)
    steps = router.routes((120.0, 23.0), (120.1, 23.0), -10.0)[0]["legs"][0]["steps"]
    self.assertEqual([a.get("heading") for a in asked], [350, None])
    self.assertEqual(steps[-1]["bannerInstructions"][0]["primary"]["text"], offline_route.ARRIVED)

  def test_a_turn_that_the_line_does_not_show(self):
    for end, said, expected in (([120.002, 23.0], "right", "straight"), ([120.001, 22.999], "right", "right"), ([120.001, 23.001], "right", "straight"),
                                ([120.001, 23.001], "sharp left", "sharp left"), ([120.002, 23.0002], "left", "straight"),
                                ([120.002, 23.0], "slight right", "slight right")):
      steps = json.loads(json.dumps(STEPS))
      steps[1]["geometry"]["coordinates"][1] = end
      steps[1]["maneuver"] = {"type": "continue", "modifier": said}
      steps[0]["bannerInstructions"][0]["primary"].update(type="continue", modifier=said)
      offline_route.check_turns(steps)
      self.assertEqual((steps[1]["maneuver"]["modifier"], steps[0]["bannerInstructions"][0]["primary"]["modifier"]), (expected, expected), (end, said))

  def test_a_map_that_drives_on_the_left(self):
    router, answer = offline_route.OfflineRouter(self.root), json.loads(json.dumps(ANSWER))
    answer["routes"][0]["legs"][0]["steps"][0]["driving_side"] = "left"
    router._open = lambda: Obj(route=lambda question: json.dumps(answer))
    with self.assertRaises(ValueError):
      router.routes((120.0, 23.0), (120.1, 23.0))

  def test_streets_without_a_name(self):
    def step(name, distance, said, kind="turn", modifier="right"):
      return {"name": name, "distance": distance, "maneuver": {"type": "turn"},
              "bannerInstructions": [{"primary": {"text": said, "type": kind, "modifier": modifier}}]}
    for steps, expected in (([step("台江大道", 6000, "右转。"), step("", 200, "和順路"), step("和順路", 50, "x")], "往和順路"),
                            ([step("台江大道", 6000, "右转。"), step("", 2000, "和順路"), step("和順路", 50, "x")], "從台江大道"),
                            ([step("", 100, "右转。"), step("", 2000, "x")], "右轉"),
                            ([step("", 100, "在岔路口保持左侧。", "fork", "slight left"), step("", 2000, "x")], "靠左"),
                            ([step("台江大道", 100, "中山路"), step("中山路", 100, "x")], "中山路"),
                            ([step("台江大道", 100, "目的地在右侧。", "arrive")], offline_route.ARRIVED)):
      offline_route.name_turns(steps)
      self.assertEqual(steps[0]["bannerInstructions"][0]["primary"]["text"], expected)

  def test_navd(self):
    engine = navd.RouteEngine.__new__(navd.RouteEngine)
    engine.params, engine.last_position, engine.course = {offline_route.PARAM: True}, (120.0, 23.0), Obj(degrees=90.0)
    engine.offline = mock.Mock(routes=mock.Mock(return_value=ANSWER["routes"]))
    engine.mapbox_token, engine.api, engine.mapbox_host = "t", None, "https://example.com"
    self.assertFalse(engine.offline_route((120.001, 23.001)))  # nothing is installed
    with mock.patch.object(offline_route, "enabled", return_value=True), mock.patch("requests.get", side_effect=AssertionError) as get:
      engine.calculate_route((120.001, 23.001))
      self.assertEqual((len(engine.route), engine.step_idx, engine.requested_at, engine.recompute_hold), (2, 0, (120.0, 23.0), navd.OFFLINE_HOLD))
      self.assertEqual(engine.next_corner(), "90")
      get.assert_not_called()
      engine.offline.routes.side_effect = RuntimeError
      get.side_effect = navd.requests.exceptions.ConnectionError
      engine.calculate_route((120.001, 23.001))  # Mapbox is asked instead
      get.assert_called_once()
      self.assertIsNone(engine.route)

  def test_the_page(self):
    trip = server.Trip({offline_route.PARAM: True})
    trip.router = mock.Mock(routes=mock.Mock(return_value=ANSWER["routes"]))
    data = {"from": [120.0, 23.0], "to": [120.001, 23.001], "heading": 90}
    self.assertEqual(trip.handle("/plan", data), {"routes": []})
    with mock.patch.object(offline_route, "enabled", return_value=True):
      self.assertEqual(trip.handle("/plan", data), {"routes": ANSWER["routes"]})
      self.assertEqual(len(server.clean_route({"steps": STEPS, "name": "", "assist": 1, "longitude": 120.0, "latitude": 23.0})["steps"]), 2)
      trip.router.routes.side_effect = RuntimeError
      self.assertEqual(trip.handle("/plan", data | {"heading": None}), {"routes": []})
      for bad in ({"from": [200, 0]}, {"to": [1]}, {"heading": "n"}):
        with self.assertRaises((ValueError, IndexError)):
          trip.handle("/plan", data | bad)


class TestMap(Folder):
  def release(self, tiles=b"tiles" * 1000, engine_hash=None, cut=False):
    wheel = io.BytesIO()
    with zipfile.ZipFile(wheel, "w") as z:
      z.writestr("valhalla/__init__.py", "")
      z.writestr("valhalla/bin/tool", "x")
    packed, engine = zstandard.compress(tiles), wheel.getvalue()
    digest = lambda b: hashlib.sha256(b).hexdigest()  # noqa: E731
    manifest = {"made": "2026-12-29", "tiles": {"name": "t.zst", "size": len(packed), "sha256": digest(packed), "unpacked": len(tiles)},
                "engine": {"name": "e.whl", "size": len(engine), "sha256": digest(engine)}}
    files = {"manifest.json": json.dumps(manifest).encode(), "t.zst": packed[:-1] if cut else packed, "e.whl": engine}
    release = [{"tag_name": f"valhalla-tw-{n}", "assets": [{"name": k, "browser_download_url": f"{n}/{k}"} for k in files]} for n in (9, 10)]

    def get(url, **kwargs):
      data = json.dumps(release).encode() if url == offline_map.RELEASES else files[url.removeprefix("10/")]
      answer = mock.MagicMock(json=lambda: json.loads(data), iter_content=lambda n: [data])
      answer.__enter__.return_value = answer
      return answer
    self.enterContext(mock.patch.object(offline_map.requests, "get", side_effect=get))
    self.enterContext(mock.patch.object(offline_map, "ENGINE_SHA256", engine_hash or digest(engine)))
    self.enterContext(mock.patch.object(offline_map.shutil, "disk_usage", return_value=Obj(free=10**12)))

  def test_install_and_again(self):
    for tiles in (b"one" * 500, b"two" * 700):
      self.release(tiles)
      offline_map.install(self.root)
      self.assertEqual((self.root / offline_route.TILES).read_bytes(), tiles)
      self.assertEqual(sorted(p.name for p in self.root.iterdir()), sorted((offline_route.ENGINE, offline_route.TILES, offline_route.MANIFEST)))
      self.assertEqual([p.name for p in (self.root / offline_route.ENGINE / "valhalla").iterdir()], ["__init__.py"])
      self.assertTrue(offline_route.installed(self.root))

  def test_a_bad_download_leaves_nothing(self):
    self.release(cut=True)
    with self.assertRaises(RuntimeError):
      offline_map.install(self.root)
    self.assertEqual(list(self.root.iterdir()), [])

  def test_only_the_known_engine_runs(self):
    self.release(engine_hash="0" * 64)
    with self.assertRaises(RuntimeError):
      offline_map.install(self.root)
    self.assertFalse(offline_route.installed(self.root))


if __name__ == "__main__":
  unittest.main()
