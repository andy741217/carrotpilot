"""Offline tests for the phone map server."""
import http.client
import importlib.util
import json
import math
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

spec = importlib.util.spec_from_file_location("mapweb_server", Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/server.py")
server = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = server
spec.loader.exec_module(server)


class Sm(dict):
  def __init__(self, **messages):
    super().__init__(messages)
    self.seen = self.alive = self.valid = {name: name in messages for name in server.SERVICES}
    self.updated = self.seen
    self.logMonoTime = dict.fromkeys(server.SERVICES, int(9.98e9))


def car_state():
  return Obj(steeringAngleDeg=0.0, vEgo=10.0, vEgoCluster=10.2, vCruiseCluster=50.0, leftBlindspot=False, rightBlindspot=True,
             brakePressed=False, aEgo=-1.0, leftBlinker=False, rightBlinker=True)


class TestSnapshot(unittest.TestCase):
  def snapshot(self, sm, long_only=False):
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True, long_only=lambda: long_only)
      for t in (9.0 + i / 20 for i in range(20)):  # radar targets have to be seen driving first
        snapshot.filter.update(sm["radarTracks"].displayPoints if "radarTracks" in sm else [], [], 10.0, 0.0, t)
      return json.loads(snapshot.update(sm, 10.0))

  def test_nothing_running(self):
    self.assertFalse(self.snapshot(Sm())["live"])

  def test_whether_the_model_sees_the_route(self):
    model = Obj(laneLines=[], laneLineProbs=[], roadEdges=[], roadEdgeStds=[], position=Obj(x=[], y=[]), parallaxHead="V4.2.25", parallaxNav=True)
    out = self.snapshot(Sm(carState=car_state(), modelV2=model))
    self.assertEqual((out["sees"], out["notes"][0]), (1, "PARALLAX V4.2.25"))
    out = self.snapshot(Sm(carState=car_state(), modelV2=model), long_only=True)  # Big steers, it does not see the route
    self.assertNotIn("sees", out)
    self.assertEqual(out["notes"][0], "PARALLAX V4.2.25 只管加減速")
    model.parallaxHead = ""
    self.assertNotIn("sees", self.snapshot(Sm(carState=car_state(), modelV2=model)))

  def test_our_own_turn_signal(self):
    sm = Sm(carState=car_state(), customReservedRawData1=b"left")
    self.assertEqual(self.snapshot(sm)["signal"], "left")
    sm.logMonoTime["customReservedRawData1"] = int(8e9)
    self.assertEqual(self.snapshot(sm)["signal"], "")
    self.assertEqual(self.snapshot(Sm(carState=car_state()))["signal"], "")

  def test_who_uses_the_turn_signals(self):
    data = {"on": "left", "by": "phone", "driver": "", "auto": ["off"], "lamps": [1, 0]}
    cs = car_state()
    cs.rightBlinker = False
    out = self.snapshot(Sm(carState=cs, customReservedRawData2=json.dumps(data).encode()))
    self.assertEqual((out["signals"], out["lamps"]), (data, [1, 1, 0]))
    self.assertNotIn("signals", self.snapshot(Sm(carState=cs)))

  def test_missing_parts(self):
    out = self.snapshot(Sm(carState=car_state()))
    self.assertEqual((out["speed"], out["set"], out["blind"], out["engaged"]), (37, 50, [0, 1], False))
    self.assertEqual(out["notes"], ["RADAR OFF", "NO GPS"])
    self.assertEqual(out["lamps"], [1, 0, 1])

  def test_vehicles(self):
    errors = Obj(**dict.fromkeys(server.RADAR_ERRORS, False))
    points = [Obj(radarSource="frontRadar", trackId=1, dRel=20.0, yRel=0.1, vRel=0.0, trackState=0),
              Obj(radarSource="frontRadar", trackId=2, dRel=float("nan"), yRel=0, vRel=0, trackState=0),
              Obj(radarSource="frontRadar", trackId=3, dRel=30.0, yRel=6.0, vRel=-10.0, trackState=0)]
    out = self.snapshot(Sm(carState=car_state(), radarTracks=Obj(errors=errors, points=points[:1], displayPoints=points)))
    self.assertEqual(out["vehicles"], [[20.0, 0.1, "front", 0, 0.0]])
    self.assertEqual(out["returns"], [])  # the stationary one is not sent


class TestSteering(unittest.TestCase):
  """The numbers of the steering on the page, for an EV6 with the harness"""
  def setUp(self):
    from opendbc.car.car_helpers import interfaces
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    CP = interfaces[CAR.KIA_EV6].get_non_essential_params(CAR.KIA_EV6)
    CP.flags |= int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.CP = CP
    self.vehicle = Obj(stiffnessFactor=1.0, steerRatio=16.0, roll=0.02, angleOffsetDeg=1.5)
    self.output = Obj(actuatorsOutput=Obj(torque=0.25, torqueOutputCan=68.0))

  def steering(self, mode=1):
    from opendbc.car.structs import car
    data = self.CP if isinstance(self.CP, bytes) else car.CarParams.new_message(**self.CP.to_dict()).to_bytes()
    return server.Steering(Params(CarParams=data, Ev6AngleServo=mode))

  def controls(self, curvature=0.0, active=True):
    torque = Obj(active=active)
    return Obj(desiredCurvature=curvature, lateralControlState=Obj(which=lambda: "torqueState", torqueState=torque))

  def car(self, angle=0.0, speed=10.0):
    state = car_state()
    state.steeringAngleDeg, state.vEgo = angle, speed
    return state

  def test_the_target_is_the_wheel_when_the_car_does_what_is_asked(self):
    from opendbc.car.vehicle_model import VehicleModel
    VM = VehicleModel(self.CP)
    VM.update_params(1.0, 16.0)
    for angle in (-90.0, -5.0, 0.0, 12.0):  # controlsd: how the wheel becomes a curvature
      curvature = -VM.calc_curvature(math.radians(angle - 1.5), 10.0, 0.02)
      out = self.steering()(self.car(angle), self.controls(curvature), self.output, self.vehicle, 10.0)
      self.assertAlmostEqual(out["target"], angle, delta=0.06)
      self.assertEqual((out["wheel"], out["torque"], out["raw"], out["servo"]), (angle, 25, 68, 1.0))

  def test_who_steers(self):
    def share(mode, speed):
      return self.steering(mode)(self.car(speed=speed), self.controls(), self.output, self.vehicle, 10.0)["servo"]
    self.assertEqual([share(1, v) for v in (10.0, 26.0)], [1.0, 0.0])
    self.assertEqual([share(2, v) for v in (26.0, 37.0)], [1.0, 0.0])
    self.assertTrue(0 < share(1, 24.2) < 1)
    self.assertEqual(share(0, 10.0), 0.0)
    self.CP.flags = 0  # another car or no harness: the servo never runs
    self.assertEqual(share(1, 10.0), 0.0)

  def test_only_the_wheel_when_nobody_steers(self):
    for controls, output in ((None, self.output), (self.controls(), None), (self.controls(active=False), self.output)):
      self.assertEqual(self.steering()(self.car(-3.14), controls, output, self.vehicle, 10.0), {"wheel": -3.1})

  def test_missing_and_odd_values(self):
    out = self.steering()(self.car(), self.controls(float("nan")), self.output, self.vehicle, 10.0)
    self.assertNotIn("target", out)
    self.assertNotIn("target", server.Steering(Params())(self.car(), self.controls(), self.output, self.vehicle, 10.0))  # no CarParams yet
    self.assertIsNone(self.steering()(self.car(float("nan")), None, None, None, 10.0))

  def test_the_map_goes_on_without_it(self):
    log, sm = [], Sm(carState=car_state())
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True, log.append, steering=mock.Mock(side_effect=ValueError))
      for t in (10.0, 10.05):
        out = json.loads(snapshot.update(sm, t))
    self.assertEqual((out["speed"], "steer" in out, len(log)), (37, False, 1))


class Params(dict):
  def put(self, key, value, block=False):
    self[key] = json.loads(json.dumps(value))

  put_bool = put

  def remove(self, key):
    self.pop(key, None)


def a_route(**changes):
  step = {"distance": 80.0, "duration": 9.0, "geometry": {"coordinates": [[120.2, 23.0], [120.201, 23.0]], "type": "LineString"}, "intersections": [1],
          "bannerInstructions": [{"distanceAlongGeometry": 80.0, "primary": {"text": "左轉", "type": "turn", "modifier": "left", "components": []}, "secondary": None}]}
  return {"name": "家", "longitude": 120.3, "latitude": 23.1, "assist": 1, "steps": [step]} | changes


class TestPhoneSignal(unittest.TestCase):
  def test_presses_and_repeats(self):
    params = Params()
    trip = server.Trip(params)
    first = trip.handle("/signal", {"side": "left"})["id"]
    stored = params["Ev6PhoneSignal"]
    self.assertEqual((stored["side"], stored["id"]), ("left", first))
    self.assertEqual(trip.handle("/signal", {"repeat": first})["id"], first)
    self.assertGreaterEqual(params["Ev6PhoneSignal"]["time"], stored["time"])
    off = trip.handle("/signal", {"side": ""})["id"]
    self.assertGreater(off, first)
    self.assertEqual(trip.handle("/signal", {"repeat": first})["id"], 0)  # a late repeat does not bring it back
    self.assertEqual(trip.handle("/signal", {"repeat": off})["id"], 0)
    self.assertEqual(params["Ev6PhoneSignal"]["side"], "")
    for wrong in ({"side": "up"}, {}):
      with self.assertRaises((ValueError, KeyError)):
        trip.handle("/signal", wrong)

  def test_the_switch(self):
    params = Params()
    trip = server.Trip(params)
    trip.handle("/autosignal", {"on": False})
    self.assertIs(params["Ev6NavSignal"], False)
    with self.assertRaises(ValueError):
      trip.handle("/autosignal", {"on": 1})


class TestServer(unittest.TestCase):
  def setUp(self):
    self.made = 0

    def make():
      self.made += 1
      return lambda: (b'{"live":true}', (1, b'{"id":1,"roads":[]}'), b"[23.0,120.2,1.5,10.0,0.3]", (1, b"[[120.2,23.0]]"))
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.token = Path(folder.name) / "token"
    patcher = mock.patch.object(server, "TOKEN_FILE", self.token)
    patcher.start()
    self.addCleanup(patcher.stop)
    self.feed = server.Feed(make)
    self.params = Params()
    self.http = server.Server(("127.0.0.1", 0), server.make_handler(self.feed, server.Trip(self.params)))
    threading.Thread(target=self.http.serve_forever, daemon=True).start()
    self.addCleanup(self.http.server_close)
    self.addCleanup(self.http.shutdown)

  def get(self, path, host="192.168.1.108:8099"):
    connection = http.client.HTTPConnection("127.0.0.1", self.http.server_port, timeout=3)
    self.addCleanup(connection.close)
    connection.request("GET", path, headers={"Host": host})
    return connection.getresponse()

  def test_page_and_errors(self):
    self.assertIn(b"<canvas", self.get("/").read())
    self.assertEqual(self.get("/../server.py").status, 404)
    self.assertEqual(self.get("/", "example.com").status, 403)
    self.assertEqual(self.made, 0)  # looking at the page alone reads nothing from the car

  def test_car_model(self):
    data = self.get("/car").read()
    vertices, indices = (int.from_bytes(data[i:i + 4], "little") for i in (4, 8))
    self.assertEqual((data[:4], len(data)), (b"CAR1", 60 + 16 * vertices + 2 * indices))
    with mock.patch.object(server, "CAR_FILE", self.token):
      self.assertEqual(self.get("/car").status, 404)

  def test_mapbox_only_with_a_public_token(self):
    good = "pk." + "a1B-_." * 8
    for text, token in ((None, None), ("", None), ("sk." + "a" * 60, None), (good + '"<', None), (good + "\n", good)):
      if text is not None:
        self.token.write_text(text)
      self.assertEqual(json.loads(self.get("/config").read())["mapbox"], token)
      self.assertEqual("api.mapbox.com" in self.get("/").getheader("Content-Security-Policy"), token is not None)

  def test_position_is_sent_only_for_mapbox(self):
    def first_lines(path):
      stream = self.get(path)
      self.addCleanup(stream.close)
      return b"".join(stream.readline() for _ in range(12))
    self.assertNotIn(b"120.2", first_lines("/feed?geo=1"))  # no token
    self.token.write_text("pk." + "a" * 40)
    self.assertNotIn(b"120.2", first_lines("/feed"))
    self.assertIn(b"event: geo\ndata: [23.0,120.2,1.5,10.0,0.3]\n", first_lines("/feed?geo=1"))

  def post(self, path, data, **headers):
    connection = http.client.HTTPConnection("127.0.0.1", self.http.server_port, timeout=3)
    self.addCleanup(connection.close)
    host = "192.168.1.108:8099"
    connection.request("POST", path, data if isinstance(data, bytes) else json.dumps(data),
                       {"Host": host, "Origin": f"http://{host}", "Content-Type": "application/json"} | headers)
    return connection.getresponse()

  def test_route(self):
    self.token.write_text("pk." + "a" * 40)
    answer = json.loads(self.post("/route", a_route()).read())
    self.assertEqual(answer, {"trip": {"name": "家", "assist": 1}})
    self.assertEqual(json.loads(self.get("/config").read())["trip"], answer["trip"])
    saved = self.params["NavDestination"]
    self.assertEqual(sorted(saved["steps"][0]), ["bannerInstructions", "distance", "duration", "geometry", "maneuver"])
    self.assertEqual(json.loads(self.post("/assist", {"assist": 2}).read())["trip"]["assist"], 2)
    self.assertEqual(self.params["NavDestination"], saved | {"assist": 2})
    self.post("/stop", {}).read()
    self.assertNotIn("NavDestination", self.params)

  def test_route_is_checked(self):
    self.token.write_text("pk." + "a" * 40)
    step = a_route()["steps"][0]
    for bad in (b"{", b"[]", a_route(assist=3), a_route(assist=True), a_route(steps=[]), a_route(latitude=100), a_route(longitude="1"), a_route(latitude=float("nan")),
                a_route(steps=[step | {"distance": -1}]), a_route(steps=[step | {"geometry": {"coordinates": [[1, 2]]}}])):
      self.assertEqual(self.post("/route", bad).status, 400, bad)
    self.assertEqual(self.post("/other", {}).status, 404)
    self.assertEqual(self.params, {})

  def test_other_sites_cannot_set_a_route(self):
    self.assertEqual(self.post("/route", a_route()).status, 403)  # no Mapbox
    self.token.write_text("pk." + "a" * 40)
    for headers in ({"Origin": "http://example.com"}, {"Host": "example.com", "Origin": "http://example.com"}, {"Content-Type": "text/plain"}):
      self.assertEqual(self.post("/route", a_route(), **headers).status, 403)
    self.assertEqual(self.params, {})

  def test_places(self):
    with tempfile.TemporaryDirectory() as folder, mock.patch.object(server, "PLACES_FILE", Path(folder) / "places.json"):
      places = server.Places()
      home, work = {"name": "家", "lon": 120.2, "lat": 23.0}, {"name": "公司", "lon": 120.3, "lat": 23.1}
      self.assertEqual(places.show(), [])
      places.keep(home)
      self.assertEqual(places.keep(work), [home, work])
      self.assertEqual(server.Places().show(), [home, work])  # still there after a restart
      moved = home | {"lat": 23.05}
      self.assertEqual(places.keep(moved), [moved, work])
      self.assertEqual(places.keep(home | {"name": "老家", "was": "家"}), [home | {"name": "老家"}, work])
      self.assertEqual(places.keep(home | {"name": "公司", "was": "老家"}), [home | {"name": "公司"}])
      for bad in ({"name": " "}, {"lat": 91}, {"lon": "x"}, {"lon": float("nan")}):
        with self.assertRaises((ValueError, TypeError)):
          places.keep(home | bad)
      self.assertEqual(places.forget({"name": "公司"}), [])
      for i in range(server.MAX_PLACES):
        places.keep(home | {"name": str(i)})
      with self.assertRaises(ValueError):
        places.keep(home)
      self.assertEqual(len(places.show()), server.MAX_PLACES)
      server.PLACES_FILE.write_text("{broken")
      self.assertEqual(places.show(), [])

  def test_only_short_map_links_are_followed(self):
    self.token.write_text("pk." + "a" * 40)
    for url in ("http://maps.app.goo.gl/x", "https://192.168.1.1/", "https://maps.app.goo.gl@example.com/x", "file:///data", 5):
      self.assertEqual(self.post("/link", {"url": url}).status, 400)

  def test_feed_shares_one_reader(self):
    streams = [self.get("/feed") for _ in range(server.MAX_CLIENTS)]
    for stream in streams:
      self.assertEqual([stream.readline() for _ in range(4)], [b"event: roads\n", b'data: {"id":1,"roads":[]}\n', b"\n", b'data: {"live":true}\n'])
    self.assertEqual(self.get("/feed").status, 503)
    self.assertEqual(self.made, 1)
    for stream in streams:
      stream.close()
    deadline = time.monotonic() + 5
    while self.feed.clients and time.monotonic() < deadline:
      time.sleep(0.05)
    self.assertEqual(self.feed.clients, 0)


if __name__ == "__main__":
  unittest.main()
