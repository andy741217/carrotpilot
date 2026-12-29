"""Offline tests for Parallax with the route of the phone map: the route reaches the head, the head follows it, and everything falls back."""
import contextlib
import gzip
import hashlib
import http.server
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.parallax import download, live, mapinput
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.tests.test_v4 import inputs
from openpilot.selfdrive.modeld.parallax.vision.taps import STOCK, WIDTH
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.navigation import navd, tiles
from openpilot.selfdrive.navigation.model_map import ModelMap, tile_roads
from openpilot.selfdrive.navigation.renderer import MapRenderer
from openpilot.selfdrive.navigation.route import RouteTracker
from openpilot.selfdrive.navigation.vector_tile import decode_roads

HOME = (120.2, 23.0)  # a place in Tainan
SLICES = {'lane_lines': (0, 528), 'lane_lines_prob': (528, 536), 'road_edges': (536, 800), 'meta': (800, 855), 'desire_pred': (855, 887),
          'pose': (887, 899), 'wide_from_device_euler': (899, 905), 'road_transform': (905, 917), 'plan': (917, 1907), 'lead': (1907, 2051),
          'lead_prob': (2051, 2054), 'desire_state': (2054, 2062), 'action': (2062, 2066), 'hidden_state': (2066, 18450)}


def varint(value):
  out = b""
  while value > 127:
    out += bytes([value & 127 | 128])
    value >>= 7
  return out + bytes([value])


def field(number, value):
  return varint(number << 3) + varint(value) if isinstance(value, int) else varint(number << 3 | 2) + varint(len(value)) + value


def mapbox_tile(roads):
  """[(class, structure, [(x, y) of 4096])] as a tile of Mapbox Streets"""
  keys, values, features = [b"class", b"structure"], [], b""
  for kind, structure, points in roads:
    tags = b""
    for key, value in enumerate((kind, structure)):
      values.append(value.encode())
      tags += varint(key) + varint(len(values) - 1)
    lines, at = b"", (0, 0)
    for i, point in enumerate(points):
      if i < 2:
        lines += varint(9) if i == 0 else varint((len(points) - 1) << 3 | 2)
      for a, b in zip(point, at, strict=True):
        lines += varint((a - b) << 1 ^ (a - b) >> 63)
      at = point
    features += field(2, field(2, tags) + field(3, 2) + field(4, lines))
  layer = field(15, 2) + field(1, b"road") + features + b"".join(field(3, k) for k in keys) + b"".join(field(4, field(1, v)) for v in values)
  return field(3, layer + field(5, 4096))


def meters(east, north):
  return HOME[0] + east / (111195 * np.cos(np.radians(HOME[1]))), HOME[1] + north / 111195


def steps(turn):
  """100 m to the north, a junction, then 300 m: 'left', 'right' or None for straight on"""
  side = {"left": -1, "right": 1, None: 0}[turn]
  after = [(0, 100), (side * 300, 100)] if side else [(0, 100), (0, 400)]
  make = [("depart", "", [(0, -100), (0, 100)]), ("turn", turn, after)] if side else [("depart", "", [(0, -100), (0, 100), (0, 400)])]
  make.append(("arrive", "", [after[-1], after[-1]]))
  return [{"distance": 200, "duration": 20, "bannerInstructions": [], "maneuver": {"type": kind, "modifier": modifier},
           "geometry": {"coordinates": [list(meters(*p)) for p in line]}} for kind, modifier, line in make]


def nav_route(turn):
  sent = {}
  engine = navd.RouteEngine(None, Obj(send=lambda name, msg: sent.update({name: msg})), Obj(get=lambda key: None))
  engine.mapbox_token = "pk.x"
  engine.set_route(steps(turn))
  engine.send_route()
  return sent["navRoute"].navRoute


def crossing():
  """The roads of the junction as a loaded Mapbox archive"""
  archive = tiles.MapboxTiles("pk.x")
  renderer = MapRenderer(archive)
  zoom = renderer.zoom
  count = 1 << zoom
  from openpilot.selfdrive.navigation.renderer import mercator
  for x, y in {(int(px * count) + i, int(py * count) + j) for px, py in mercator(np.array([HOME])) for i in (-1, 0, 1) for j in (-1, 0, 1)}:
    def inside(p, x=x, y=y):
      return tuple(int(v) for v in np.round((mercator(np.array([meters(*p)]))[0] * count - [x, y]) * 4096))
    archive.tiles[(zoom, x, y)] = gzip.compress(mapbox_tile([("primary", "none", [inside((0, -900)), inside((0, 900))]),
                                                             ("street", "none", [inside((-900, 100)), inside((900, 100))]),
                                                             ("path", "none", [inside((-900, 50)), inside((900, 50))])]))
  return renderer


class NavSm(dict):
  def __init__(self, at, speed=8.0, course=0.0):
    now = time.monotonic()
    longitude, latitude = meters(*at)
    gps = Obj(longitude=longitude, latitude=latitude, bearingDeg=course, speed=speed, horizontalAccuracy=2.0, hasFix=True)
    super().__init__(gpsLocation=gps, gpsLocationExternal=Obj(hasFix=False), carState=Obj(vEgo=speed, gearShifter="drive"),
                     deviceMotion=Obj(angularVelocityDevice=Obj(z=0.0, valid=True)))
    self.valid = self.alive = {"gpsLocation": True, "gpsLocationExternal": False, "carState": True}
    self.recv_time = {"gpsLocation": now}
    self.logMonoTime = {"gpsLocation": int(now * 1e9)}


def map_message(turn, at=(0.0, 40.0), route=True):
  model_map, renderer = ModelMap(v4.weights()), crossing()
  model_map.parked = Path(tempfile.mkdtemp()) / "parked.json"
  message = nav_route(turn)
  if route:
    model_map.set_route(message, RouteTracker(np.array([(c.longitude, c.latitude) for c in message.coordinates])))
  sm = NavSm(at)
  model_map.look(sm)
  return model_map.update(sm, renderer, Obj(renderer_around=lambda *args: renderer))


class TestMap(unittest.TestCase):
  def test_the_route_message_has_the_turns(self):
    self.assertEqual([(m.index, m.type, m.modifier) for m in nav_route("left").maneuvers], [(0, "depart", ""), (2, "turn", "left"), (4, "arrive", "")])

  def test_mapbox_roads(self):
    roads = decode_roads(mapbox_tile([("motorway_link", "bridge", [(0, 0), (4096, 2048)]), ("path", "none", [(0, 0), (9, 9)]),
                                      ("street", "tunnel", [(5, 5), (8, 8), (9, 20)])]))
    self.assertEqual([(r.kind, r.detail, r.bridge, r.tunnel, len(r.points)) for r in roads],
                     [("highway", "motorway_link", True, False, 2), ("minor_road", "street", False, True, 3)])
    np.testing.assert_allclose(roads[0].points, [[0, 0], [1, .5]])
    _, _, level = tile_roads(mapbox_tile([("primary", "none", [(0, 0), (9, 9)]), ("street", "none", [(0, 0), (9, 9)])]))
    self.assertEqual(level.tolist(), [mapinput.ROAD_LEVEL["primary"], mapinput.ROAD_LEVEL["street"]])

  def test_a_tile_that_was_not_loaded_is_no_map(self):
    archive = tiles.MapboxTiles("pk.secret")
    self.assertIsNone(archive.get(15, 1, 1))
    archive.session = Obj(get=mock.Mock(side_effect=tiles.requests.ConnectionError("https://api.mapbox.com/?access_token=pk.secret")))
    with self.assertRaises(OSError) as error:
      archive.prefetch([(15, 1, 1)])
    self.assertNotIn("secret", str(error.exception))

  def test_which_basemap(self):
    with mock.patch.object(tiles, "mapbox_token", lambda: "pk.x"):
      self.assertIsInstance(tiles.open_archive(), tiles.MapboxTiles)

  def test_the_numbers_tell_the_turn(self):
    for turn, side in (("left", -1), ("right", 1)):
      msg = map_message(turn)
      self.assertTrue(msg.valid)
      self.assertFalse(msg.navModelInput.roadsOnly)
      numbers = msg.navModelInput.numbers
      self.assertEqual((numbers[mapinput.GROUPS.index("turn")], numbers[len(mapinput.GROUPS)]), (1, side))
      self.assertAlmostEqual(numbers[len(mapinput.GROUPS) + 1] * 90, side * 90, delta=10)  # the angle
    straight = map_message(None)
    self.assertTrue(straight.valid)
    self.assertEqual(straight.navModelInput.numbers[mapinput.GROUPS.index("turn")], 0)

  def test_off_the_route(self):
    self.assertTrue(map_message("left", at=(120.0, 100.0), route=False).navModelInput.roadsOnly)


def state():
  s = modeld.ModelState.__new__(modeld.ModelState)
  s.output_slices = {key: slice(*bounds) for key, bounds in SLICES.items()}
  s.parser = Parser()
  s.parallax_runner = ParallaxRunner(context=V4Context(max_bridge=live.PARALLAX_MAX_BRIDGE), heads=v4.V4Head())
  return s


def drive(feature=None, frames=60, left=False, right=False, speed=8.0, skip=(), long_only=False):
  """modeld's steps on made-up camera outputs, returns the messages"""
  s, publish, out = state(), modeld.PublishState(), []
  row = np.zeros(WIDTH, np.float32)
  row[2066:18450] = np.asarray(v4.weights()["ctx.grid_mean"], np.float32).ravel()[-512:].repeat(32).reshape(512, 32).T.ravel()
  plan = row[917:917 + ModelConstants.IDX_N * ModelConstants.PLAN_WIDTH].reshape(ModelConstants.IDX_N, -1)
  plan[:, Plan.POSITION.start], plan[:, Plan.VELOCITY.start] = np.array(ModelConstants.T_IDXS) * speed, speed
  car = Obj(vEgo=speed, gearShifter="drive", leftBlinker=left, rightBlinker=right, leftBlindspot=False, rightBlindspot=False)
  for i in range(frames):
    s.parallax_runner.nav = feature
    valid = i not in skip
    early = live.parallax_begin(s.parallax_runner, i, i * 50_000_000, car, 0.0, valid)
    outputs = s._decode_output(row.copy())
    msg = messaging.new_message("modelV2")
    action = log.ModelDataV2.Action(desiredCurvature=0.123)
    modeld.fill_model_msg(msg, outputs, action, publish, i, i, i, 0., i * 50_000_000, 0., True)
    drives = live.parallax_step(s.parallax_runner, msg.modelV2, s.parallax_row, valid, early)
    if drives:
      action = live.parallax_output(s.parallax_runner, msg.modelV2, action if long_only else None)
    msg.modelV2.action = action
    out.append((drives, msg.modelV2))
  return out


class TestDrive(unittest.TestCase):
  def test_big_drives_until_the_head_is_warm_and_the_head_is_named(self):
    out = drive()
    self.assertFalse(out[0][0])
    self.assertAlmostEqual(out[0][1].action.desiredCurvature, 0.123, places=5)
    self.assertTrue(out[-1][0])
    self.assertNotAlmostEqual(out[-1][1].action.desiredCurvature, 0.123, places=3)
    self.assertEqual((out[-1][1].parallaxHead, out[-1][1].parallaxNav), ("V4.4.4", False))

  def test_the_path_is_the_one_that_is_driven(self):
    model = drive()[-1][1]
    n = ModelConstants.IDX_N
    self.assertEqual([len(v) for v in (model.position.x, model.position.y, model.position.z, model.velocity.x, model.orientationRate.z)], [n] * 5)
    self.assertTrue((np.diff(model.position.x) >= 0).all())  # else radard cannot use it
    self.assertEqual((model.position.x[0], model.position.y[0]), (0, 0))

  def test_the_route_steers(self):
    """15 m before the junction, over made-up camera features: to the side of the route, and nearly straight when it goes straight on"""
    head, side = v4.V4Head(), {}
    for turn in ("left", None, "right"):
      feature = np.array(map_message(turn, at=(0.0, 85.0)).navModelInput.feature, np.float32)
      side[turn] = []
      for i in range(12):
        args, random = list(inputs(i % 3)), np.random.default_rng(i)
        for k, spread in ((4, .5), (7, .3)):  # the camera grid and the cells
          args[k] = (args[k] + random.normal(0, spread, args[k].shape)).astype(np.float32)
        head.predict(*args, nav=feature)
        side[turn].append(head.path(8.0)[-1, 2])
    mean = {turn: float(np.mean(v)) for turn, v in side.items()}
    self.assertLess(mean["left"], -5)
    self.assertGreater(mean["right"], 5)
    self.assertLess(abs(mean[None]), 2)

  def test_the_speed_only(self):
    both, speed, off = drive()[-1], drive(long_only=True)[-1], drive(frames=1)[-1]
    self.assertTrue(both[0] and speed[0] and not off[0])
    self.assertEqual((speed[1].action.desiredAcceleration, speed[1].action.shouldStop), (both[1].action.desiredAcceleration, both[1].action.shouldStop))
    self.assertAlmostEqual(speed[1].action.desiredCurvature, 0.123, places=6)  # that of Big
    self.assertNotAlmostEqual(both[1].action.desiredCurvature, 0.123, places=3)
    np.testing.assert_array_equal(speed[1].orientationRate.z, off[1].orientationRate.z)  # and its path
    self.assertFalse(np.array_equal(both[1].orientationRate.z, off[1].orientationRate.z))

  def test_a_skipped_frame_is_bridged_and_a_longer_gap_is_not(self):
    self.assertTrue(all(drives for drives, _ in drive(frames=50, skip=(45, 46))[40:]))
    self.assertFalse(drive(frames=50, skip=(45, 46, 47))[47][0])

  def test_only_the_stock_part_goes_to_the_parser(self):
    s = state()
    s._decode_output(np.zeros(WIDTH, np.float32))
    self.assertEqual(s.parallax_row.shape, (WIDTH,))
    s.parallax_runner = None
    s._decode_output(np.zeros(STOCK, np.float32))
    self.assertIsNone(s.parallax_row)


class Stop(Exception):
  pass


class Camera:
  """camerad with one narrow and one wide stream. Ends modeld's loop after LAST frames"""
  LAST = 45
  available_streams = staticmethod(lambda *args, **kwargs: {modeld.VisionStreamType.VISION_STREAM_WIDE_ROAD, modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD})
  width, height, stride, buffer_len = 1344, 760, 1344, 4
  data = np.zeros(1344 * 760 * 3 // 2, np.uint8)

  def __init__(self, *args):
    self.frame_id = -1

  def connect(self, *args):
    return True

  def recv(self, *args):
    self.frame_id += 1
    if self.frame_id >= self.LAST:
      raise Stop
    self.timestamp_sof = self.timestamp_eof = self.frame_id * 50_000_000 + 1
    return self


class TestLoop(unittest.TestCase):
  def run_loop(self, big_fails_at=None, long_only=False, asked=None, **car):
    sent, desires = [], []
    big, small = state(), state()
    small.parallax_runner = None
    row = np.zeros(WIDTH, np.float32)

    def make(s, chestnut):
      s.chestnut, s.lat_delay, s.vision_input_names, s.frames = chestnut, 0.0, ("img", "big_img"), 0

      def run(bufs, transforms, inputs, after=None):
        desires.append(int(inputs["desire_pulse"].argmax()) if inputs["desire_pulse"].any() else 0)
        s.frames += 1
        if chestnut and s.frames == big_fails_at:
          raise RuntimeError("chestnut failed")
        after()
        return s._decode_output(row.copy() if chestnut else row[:STOCK].copy())
      s.run, s.warmup = run, lambda: None
      return s

    stock_update = modeld.DesireHelper.update

    def update(helper, *args):
      stock_update(helper, *args)
      helper.desire = helper.desire if asked is None else asked

    now = time.monotonic()
    values = {"carState": log.Event.new_message().init("carState"), "carControl": Obj(latActive=True), "controlsState": Obj(curvature=0.0),
              "driverMonitoringState": Obj(isRHD=False), "narrowRoadCameraState": Obj(frameId=1, sensor="os04c10"), "lateralDelay": Obj(lateralDelay=0.2),
              "deviceState": Obj(deviceType="mici"), "extrinsicsCalibration": Obj(rpyCalib=[0.0, 0.0, 0.0], height=[1.2])}
    values["carState"].vEgo = 8.0
    for key, value in car.items():
      setattr(values["carState"], key, value)
    yes = mock.MagicMock(__getitem__=lambda self, key: True)
    sm = mock.MagicMock(__getitem__=lambda self, key: values[key], updated=yes, seen={"navInstruction": False} | dict.fromkeys(values, True),
                        logMonoTime=dict.fromkeys(values, int(now * 1e9)))
    settings = mock.MagicMock(get_bool=lambda key: False, get=lambda key, **kwargs:
                              b"" if key == "CarParams" else 0.0 if key == "CameraOffset" else long_only if key == "ParallaxLongOnly" else 1)
    with mock.patch.multiple(
        modeld, ModelState=lambda w, h, chestnut, short_ways=True: make(big if chestnut else small, chestnut),
        VisionIpcClient=Camera, SubMaster=lambda *a, **k: sm,
        PubMaster=lambda names: Obj(send=lambda name, msg: sent.append((name, msg))), Params=lambda: settings, chestnut_compiled=lambda: True,
        chestnut_present=lambda: True, wait_for_chestnut=lambda: None, config_realtime_process=lambda *args: None, get_lat_delay=lambda params, delay: delay,
        get_demo_car_params=lambda: Obj(brand="hyundai", longitudinalActuatorDelay=0.5)), \
        mock.patch("openpilot.selfdrive.controls.lib.desire_helper.Params", lambda: settings, create=True), \
        mock.patch("openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change.Params", lambda: settings, create=True), \
        mock.patch("openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire.Params", lambda: settings, create=True), \
        mock.patch("openpilot.sunnypilot.selfdrive.controls.lib.relc.Params", lambda: settings, create=True), \
        mock.patch.object(modeld.DesireHelper, "update", update), \
        mock.patch.object(modeld.messaging, "sub_sock"), mock.patch.object(modeld.messaging, "drain_sock", return_value=[]), \
        mock.patch.object(live.messaging, "recv_one_or_none", return_value=None), self.assertRaises(Stop):
      modeld.main(demo=True)
    self.sent = sent
    return [msg.modelV2 for name, msg in sent if name == "modelV2"], desires

  def test_the_head_drives(self):
    models, _ = self.run_loop()
    self.assertGreaterEqual(len(models), 40)
    self.assertEqual(models[-1].parallaxHead, "V4.4.4")
    self.assertNotEqual(models[-1].action.headCurvature, 0)
    self.assertTrue(models[-1].action.laneAssistOn)

  def test_the_steering_of_big_is_only_logged(self):
    """modelDataV2SP.modelCurvature: what Big asks for while the head drives. The command stays that of the head"""
    def drive(big):
      with mock.patch.object(modeld, "raw_curvature", lambda *args: big):
        models, _ = self.run_loop()
      return models[-1], [msg.modelDataV2SP.modelCurvature for name, msg in self.sent if name == "modelDataV2SP"][-1]
    (one, logged_one), (two, logged_two) = drive(0.01), drive(-0.02)
    self.assertAlmostEqual(logged_one, 0.01, places=6)
    self.assertAlmostEqual(logged_two, -0.02, places=6)
    self.assertEqual((one.action.headCurvature, one.action.desiredCurvature), (two.action.headCurvature, two.action.desiredCurvature))

  def test_the_driver_camera_gets_a_job_on_every_frame(self):
    """the frame's number, the calibration and the focal length of the driver camera go to its process. A process that fails does not stop the head"""
    class Net:
      def __init__(self, jobs):
        self.jobs = jobs  # None = it fails

      def collect(self):
        if self.jobs is None:
          raise RuntimeError("driver camera net failed")

      def free(self):
        return True

      def enqueue(self, job, frame_id):
        self.jobs.append((frame_id, job.view(np.float64).tolist()))

    for jobs in ([], None):
      with mock.patch.object(modeld, "start_cabin_process", mock.Mock(return_value=Net(jobs))):
        models, _ = self.run_loop()
      self.assertEqual(models[-1].parallaxHead, "V4.4.4")
      self.assertTrue(models[-1].action.laneAssistOn)
      if jobs is not None:
        self.assertGreaterEqual(len(jobs), 40)
        self.assertEqual(jobs[-1], (Camera.LAST - 1, [Camera.LAST - 1, 0, 0, 0, 567 / 4 * 3]))

  def test_the_side_views_process_gets_a_job_on_every_frame(self):
    """the frame's number, the number of the wide camera's picture, the calibration and that camera. modeld cuts nothing then, and a process that
    fails does not stop the head"""
    class Net:
      takes_job = True

      def __init__(self, jobs):
        self.jobs = jobs  # None = it fails

      def collect(self):
        if self.jobs is None:
          raise RuntimeError("side net failed")

      def free(self):
        return True

      def enqueue(self, job, frame_id):
        self.jobs.append((frame_id, job.view(np.float64).tolist()))

    for jobs in ([], None):
      with mock.patch.object(modeld, "start_side_process", mock.Mock(return_value=Net(jobs))), \
           mock.patch.object(modeld.SideStrips, "extract", side_effect=AssertionError("modeld cuts the pictures")) as cut:
        models, _ = self.run_loop()
      cut.assert_not_called()
      self.assertEqual(models[-1].parallaxHead, "V4.4.4")
      self.assertTrue(models[-1].action.laneAssistOn)
      if jobs is not None:
        self.assertGreaterEqual(len(jobs), 40)
        intrinsics = modeld.DEVICE_CAMERAS[("mici", "os04c10")].wide_road.intrinsics
        self.assertEqual(jobs[-1], (Camera.LAST - 1, [Camera.LAST - 1, Camera.LAST - 1, 0, 0, 0, *intrinsics.ravel().tolist()]))

  def test_big_is_never_asked_to_turn(self):
    _, desires = self.run_loop(asked=log.Desire.turnLeft)
    self.assertNotIn(int(log.Desire.turnLeft), desires)
    _, desires = self.run_loop(asked=log.Desire.laneChangeLeft)
    self.assertIn(int(log.Desire.laneChangeLeft), desires)

  def test_the_speed_only(self):
    models, _ = self.run_loop(long_only=True)
    action = models[-1].action
    self.assertEqual((models[-1].parallaxHead, action.laneAssistOn), ("V4.4.4", False))
    self.assertEqual(action.desiredCurvature, action.headCurvature)  # nothing is added to the steering of Big
    _, desires = self.run_loop(long_only=True, asked=log.Desire.turnLeft)
    self.assertIn(int(log.Desire.turnLeft), desires)  # Big steers, so it is asked to turn like without Parallax
    self.assertEqual(self.run_loop(long_only=True, big_fails_at=30)[0][-1].parallaxHead, "")

  def test_the_small_model_goes_on_without_the_chestnut(self):
    models, _ = self.run_loop(big_fails_at=30)
    self.assertEqual((models[-1].parallaxHead, models[-1].big, models[20].parallaxHead), ("", False, "V4.4.4"))


class TestNavReader(unittest.TestCase):
  def read(self, assist="turn", valid=True, age=0.0, alive=True, signal=None, signal_age=0.0, distance=500.0, side="", speed=8.0, reader=None):
    now = time.monotonic()
    msg = messaging.new_message("navModelInput", valid=valid)
    msg.navModelInput.feature, msg.navModelInput.targetMonoTime = [1.0] * mapinput.FEATURE, int((now - age) * 1e9)
    sm = {"navInstruction": Obj(maneuverDistance=distance, maneuverType="turn" if side else "", maneuverModifier=side,
                                allManeuvers=[Obj(type=assist, modifier="")]),
          "carState": Obj(vEgo=speed)}
    sm = mock.MagicMock(__getitem__=lambda self, key: sm_values[key], seen={"navInstruction": True}, alive={"navInstruction": alive},
                        valid={"navInstruction": True}, logMonoTime={"navInstruction": int(now * 1e9)}) if (sm_values := sm) else None
    own = None
    if signal is not None:
      own = messaging.new_message(None, valid=True, customReservedRawData1=signal, logMonoTime=int((now - signal_age) * 1e9))
    received = {"navModelInput": msg, "customReservedRawData1": own}
    # route_signal uses the same messaging module
    with mock.patch.object(live.messaging, "sub_sock", side_effect=lambda name, **kwargs: name), \
         mock.patch.object(live.messaging, "recv_one_or_none", side_effect=received.get):
      self.reader = reader or live.NavReader()
      return self.reader.update(sm, now)

  def test_only_in_the_mode_that_turns_and_only_a_fresh_map(self):
    self.assertIsNotNone(self.read())
    for case in ({"assist": "slow"}, {"assist": ""}, {"valid": False}, {"age": 1.0}, {"alive": False}):
      self.assertIsNone(self.read(**case), case)

  def test_our_own_turn_signal_for_the_head(self):
    def lamps(left=False, right=False, **kwargs):
      self.read(**({"distance": 25.0, "side": (kwargs["signal"] or b"left").decode()} | kwargs))
      return live.lamps(Obj(route_signal=self.reader.signal), Obj(leftBlinker=left, rightBlinker=right))
    self.assertEqual([lamps(signal=s) for s in (b"left", b"right", b"", None)], [(True, False), (False, True), (False, False), (False, False)])
    for case in ({"assist": "slow"}, {"assist": ""}, {"valid": False}, {"alive": False}, {"signal_age": 1.0}):  # only while it sees the route
      self.assertEqual(lamps(signal=b"left", **case), (False, False), case)
    # not where it could take it for a lane change
    for case in ({"distance": 40.0}, {"distance": 100.0}, {"speed": 9.5}, {"side": "right"}, {"side": "straight"}):
      self.assertEqual(lamps(signal=b"left", **case), (False, False), case)
    self.assertEqual(lamps(signal=b"left", speed=0.0), (True, False))
    self.assertEqual(lamps(signal=b"left", side="right", distance=300.0, reader=self.reader), (True, False))  # halfway through the turn
    self.assertEqual(lamps(signal=b"left", speed=9.5, reader=self.reader), (False, False))  # it did not turn and drives on
    self.assertEqual(lamps(signal=b"left"), (True, False))
    self.assertEqual(lamps(signal=b"", side="right", distance=300.0, reader=self.reader), (False, False))
    self.assertEqual(lamps(signal=b"left", side="right", distance=300.0, reader=self.reader), (False, False))
    self.assertEqual(lamps(right=True, signal=b"left"), (False, True))  # the driver's comes first
    self.assertEqual(live.lamps(Obj(), Obj(leftBlinker=False, rightBlinker=False)), (False, False))

  def test_the_signal_changes_only_what_the_head_does(self):
    f = np.array(map_message("left", at=(0.0, 92.0)).navModelInput.feature, np.float32)
    begin = live.parallax_begin

    def with_signal(runner, *args):
      runner.route_signal = "left"
      return begin(runner, *args)
    with mock.patch.object(live, "parallax_begin", with_signal):
      own = drive(f, frames=80)[-1][1]
    np.testing.assert_array_equal(own.orientation.z, drive(f, frames=80, left=True)[-1][1].orientation.z)  # as with the driver's
    self.assertFalse(np.array_equal(own.orientation.z, drive(f, frames=80)[-1][1].orientation.z))


class TestDownload(unittest.TestCase):
  def test_goes_on_and_checks(self):
    data = np.random.default_rng(0).bytes(3_000_000)
    asked = []

    class Handler(http.server.BaseHTTPRequestHandler):
      def log_message(self, *args):
        pass

      def do_GET(self):
        start = int(self.headers["Range"][6:-1])
        asked.append(start)
        body = data[start:start + 2_000_000]  # the line breaks after 2 MB
        self.send_response(206)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    with tempfile.TemporaryDirectory() as folder, mock.patch.multiple(
        download, FOLDER=Path(folder), MODEL=Path(folder) / "m.pkl", SIZE=len(data), SPARE=0, SHA256=hashlib.sha256(data).hexdigest(),
        URL=f"http://127.0.0.1:{server.server_port}/"):
      with self.assertRaises(OSError):
        download.download()
      self.assertFalse(download.ready())
      self.assertTrue(download.download())
      self.assertTrue(download.ready())
      self.assertEqual(asked, [0, 2_000_000])
      download.MODEL.unlink()
      with mock.patch.object(download, "SHA256", "0" * 64):
        for _ in range(2):
          with self.assertRaises(OSError):
            download.download()
        self.assertFalse(download.ready() or (Path(folder) / "m.part").exists())
      # the files of the street on the screen: the weights last
      files = tuple((name, hashlib.sha256(data).hexdigest(), len(data)) for name in ("programs_1.pkl.zst", "view.npz"))
      with mock.patch.multiple(download, REALITY=Path(folder) / "reality", REALITY_FILES=files):
        done = []
        while not download.reality_ready():
          with contextlib.suppress(OSError):
            download.download_reality()
          done.append(sorted(p.name for p in download.REALITY.iterdir()))
        self.assertEqual(done[-2:], [["programs_1.pkl.zst", "view.part"], ["programs_1.pkl.zst", "view.npz"]])
    server.shutdown()


if __name__ == "__main__":
  unittest.main()
