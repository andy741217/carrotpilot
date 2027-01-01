"""Offline tests for the phone map server."""
import http.client
import importlib.util
import json
import math
import struct
import sys
import tempfile
import threading
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

spec = importlib.util.spec_from_file_location("mapweb_server", Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/server.py")
server = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = server
spec.loader.exec_module(server)
stock_camera = sys.modules[server.StockCamera.__module__]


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
  def snapshot(self, sm):
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True)
      for t in (9.0 + i / 20 for i in range(20)):  # radar targets have to be seen driving first
        snapshot.filter.update(sm["radarTracks"].displayPoints if "radarTracks" in sm else [], [], 10.0, 0.0, t)
      return json.loads(snapshot.update(sm, 10.0))

  def test_nothing_running(self):
    self.assertFalse(self.snapshot(Sm())["live"])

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
    self.assertEqual(out["speeds"], [36])  # as fast as we are, 10 m/s

  def test_the_car_behind_when_the_left_lane_is_clear(self):
    say = lambda *tracks: server.car_behind(tracks, 25.0, 0.0, 3.6)
    self.assertEqual(say((-20.0, 7.0, -25.0), (-40.0, 0.0, 0.0), (-20.0, 3.5, -25.0)), "左後方沒看到車，請自己再確認")  # rails, our own lane
    self.assertEqual(say((-50.0, 3.5, -2.0)), "後車 83 km/h，沒有比我們快，請自己再確認")
    self.assertEqual(say((-50.0, 3.5, -2.0), (-68.9, 3.5, 5.0)), "後車 108 km/h，約 12 秒後追上，請自己再確認")

  def test_speeds(self):
    car = server.scene.Vehicle
    cars = [car(20.0, 0.0, "lead", False), car(-15.0, 3.5, "corner", False), car(40.0, 7.0, "front", True), car(30.0, -3.5, "corner", False),
            car(12.0, 3.5, "corner", False)]
    tracks = [(20.5, 0.1, -2.0), (24.0, 3.0, 9.0), (-15.2, 3.4, 5.0), (40.0, 7.0, -25.0), (12.0, 3.5, -10.2), (30.0, -3.5, float("nan"))]
    self.assertEqual(server.vehicle_speeds(cars, tracks, 10.0, 0.0, 3.6), [29, 54, None, None, 0])
    # in a bend to the left the car on the outside covers more ground
    self.assertEqual(server.vehicle_speeds(cars[1:2], [(-15.0, -3.5 + 7.0, 0.0)], 10.0, 0.1, 3.6), [35])


class TestDrvStatus(unittest.TestCase):
  def test_what_the_red_panda_repeats(self):
    drv = server.DrvStatus()
    self.assertIsNone(drv.show(10.0))
    drv.frame(10.0, bytes.fromhex("4e0100000100b20d"))  # as recorded: cruise on, no HDA
    self.assertEqual(drv.show(10.5), {"map": 1, "lfa": 0, "hda": 0, "count": 0, "cruise": 1, "presses": 0, "cars": 0})
    drv.frame(11.0, bytes((ord("N"), 1 | 2 << 1 | 0x40, 2, 1, 1 | 3 << 4, 0, 0, 0)))
    self.assertEqual(drv.show(11.5), {"map": 1, "lfa": 2, "hda": 2, "count": 1, "cruise": 1, "presses": 3, "cars": 0})
    drv.frame(12.0, bytes((ord("N"), 5, 0, 0, 1, 0x10 | 0b1001, 20, 7)))
    self.assertEqual((drv.show(12.0)["cars"], drv.show(12.0)["trial"]), (2, [7, 20]))
    for data in (b"N" * 7, b"M" + bytes(7)):
      drv.frame(12.0, data)
    self.assertIsNone(drv.show(14.1))

  def test_what_the_adas_unit_would_do(self):
    drv = server.DrvStatus()
    drv.frame(10.0, bytes.fromhex("4e0100000100b20d"))
    self.assertNotIn("steer", drv.show(10.0))
    drv.own[drv.STEER] = 10.0, (1024 - 57) << 41 | 1 << 52
    drv.own[drv.SPEED] = 10.0, 352 << 24 | 1 << 68 | (1023 - 85) << 128
    out = drv.show(10.5)
    self.assertEqual((out["steer"], out["accel"], out["lead"]), (-57, -0.8, 35))
    drv.own[drv.STEER] = 10.4, 1024 << 41
    drv.own[drv.SPEED] = 10.4, 2046 << 24 | 4 << 68 | 1023 << 128
    out = drv.show(10.5)
    self.assertEqual((out["steer"], out["accel"], out["lead"]), (None, None, None))
    self.assertNotIn("steer", drv.show(11.5))

  def test_wants_hands_on_the_wheel(self):
    drv = server.DrvStatus()
    drv.frame(10.0, bytes.fromhex("4e0100000100b20d"))
    for lamps, hands in ((0, None), (5 << 32, 1), (6 << 32, 2), (2 << 51, 3), (2 << 30, None)):
      drv.own[drv.LAMPS] = 10.0, lamps
      self.assertEqual(drv.show(10.5).get("hands"), hands)
    drv.own[drv.LAMPS] = 10.0, 5 << 32
    self.assertNotIn("hands", drv.show(11.5))

  def test_in_the_feed(self):
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True)
      self.assertNotIn("drv", json.loads(snapshot.update(Sm(carState=car_state()), 10.0)))
      snapshot.drv.frame(10.0, bytes.fromhex("4e0100000400fc0d"))
      self.assertEqual(json.loads(snapshot.update(Sm(carState=car_state()), 10.1))["drv"]["cruise"], 0)

  def test_other_messages_are_dropped_unread(self):
    server.DrvStatus().message(bytes(64))


def zones(text):
  """Bytes 5-11 of a recorded 0x165"""
  return bytes(5) + bytes.fromhex(text) + bytes(12)


class TestUltrasonic(unittest.TestCase):
  def test_recorded_frames(self):
    near = server.Ultrasonic()
    self.assertIsNone(near.show(10.0))
    for text, levels in (("1002000008 0a0c", [0, 2, 2, 0, 0, 0]), ("1b030000cc0f0c", [3, 3, 3, 0, 0, 0]), ("00000100104 00c", [0, 0, 0, 0, 1, 0]),
                         ("00100000202 00c", [0, 0, 0, 2, 0, 0]), ("00001b0030c00f", [0, 0, 0, 0, 3, 3])):
      near.frame(10.0, zones(text.replace(" ", "")))
      self.assertEqual(near.show(10.4), levels)
      self.assertIsNone(near.show(10.6))  # old
    near.frame(11.0, zones("0000000000000c"))
    self.assertIsNone(near.show(11.0))
    near.frame(12.0, b"\xff" * 24)  # no such levels
    self.assertIsNone(near.show(12.0))

  def test_only_from_the_car(self):
    from openpilot.cereal import messaging
    data, near = zones("1b030000cc0f0c"), server.Ultrasonic()
    for address, source, size, seen in ((0x165, 128, 24, 0), (0x165, 2, 24, 0), (0x165, 0, 8, 0), (0x166, 0, 24, 0), (0x165, 0, 24, 1), (0x165, 1, 24, 1)):
      near.__init__()
      event = messaging.new_message("can", 1)
      event.can[0].address, event.can[0].src, event.can[0].dat = address, source, data[:size]
      near.message(event.to_bytes())
      self.assertEqual(near.show(event.logMonoTime / 1e9) is not None, bool(seen), (address, source, size))

  def test_in_the_feed(self):
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True)
      self.assertNotIn("near", json.loads(snapshot.update(Sm(carState=car_state()), 10.0)))
      snapshot.ultrasonic.frame(10.0, zones("00001b0030c00f"))
      self.assertEqual(json.loads(snapshot.update(Sm(carState=car_state()), 10.1))["near"], [0, 0, 0, 0, 3, 3])


class TestAutoPark(unittest.TestCase):
  @staticmethod
  def frames(state, message=0, stop=0, wheel=0.0, steering=5):
    drive = state << 120 | message << 56 | stop << 144
    return (steering << 90 | (round(wheel * 10) & 0xFFFF) << 96).to_bytes(24, "little"), drive.to_bytes(32, "little")

  def feed(self, park, t, *args, **kw):
    for address, data in zip((park.STEER, park.DRIVE), self.frames(*args, **kw), strict=True):
      park.frame(t, address, data)

  def test_says_what_it_does(self):
    park = server.AutoPark()
    self.assertIsNone(park.show(10.0))
    for args, shown in (((3,), None), ((4, 0, 0, 0.0, 4), {"state": "ask", "gear": None, "stop": 0}),
                        ((5, 14, 0, -438.0), {"state": "on", "gear": "R", "stop": 0, "wheel": -438}),
                        ((5, 13, 5, 120.4), {"state": "on", "gear": "D", "stop": 1, "wheel": 120}), ((7, 8, 6, 0.0, 3), {"state": "end", "gear": None, "stop": 1})):
      self.feed(park, 10.0, *args)
      self.assertEqual(park.show(10.4), shown)
      self.assertIsNone(park.show(10.6))  # old

  def test_looks_for_a_space(self):
    park = server.AutoPark()
    for on, message, state in ((1, 128, "search"), (1, 129, "found"), (1, 130, "found"), (1, 133, None), (0, 128, None)):
      park.frame(10.0, park.DRIVE, (3 << 120 | on << 124 | message << 56).to_bytes(32, "little"))
      self.assertEqual((park.show(10.1) or {}).get("state"), state)
    for message, says in ((14, None), (1, "press"), (26, "brake")):
      park.frame(10.0, park.DRIVE, (5 << 120 | 1 << 124 | message << 56).to_bytes(32, "little"))
      self.assertEqual(park.show(10.1).get("says"), says)

  def test_only_from_the_car(self):
    from openpilot.cereal import messaging
    steer, drive = self.frames(5, 14)
    for source, seen in ((128, False), (2, False), (0, True), (1, True)):
      park, event = server.AutoPark(), messaging.new_message("can", 2)
      for frame, address, data in zip(event.can, (0x165, 0x16A), (steer, drive), strict=True):
        frame.address, frame.src, frame.dat = address, source, data
      park.message(event.to_bytes())
      self.assertEqual(park.show(event.logMonoTime / 1e9), {"state": "on", "gear": "R", "stop": 0, "wheel": 0} if seen else None)

  def test_card_only_in_reverse_or_while_it_parks(self):
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True)
      car = car_state()
      def card(gear, angle, t):
        car.gearShifter, car.steeringAngleDeg = gear, angle
        return json.loads(snapshot.update(Sm(carState=car), t)).get("park")
      self.assertIsNone(card("drive", 90.0, 10.0))
      self.assertEqual(card("reverse", 0.0, 10.1), {"reverse": 1, "bend": 0.0, "wheel": 0})
      left, right = card("reverse", 400.0, 10.2), card("reverse", -400.0, 10.3)
      self.assertAlmostEqual(left["bend"], 0.161, places=2)  # 6.2 m, as measured in reverse
      self.assertEqual(right["bend"], -left["bend"])
      self.assertIsNone(card("park", 0.0, 10.4))
      self.feed(snapshot.auto_park, 11.0, 5, 13)
      self.assertEqual(card("drive", 0.0, 11.1)["auto"]["gear"], "D")
      self.assertIsNone(card("drive", 0.0, 12.0))


  def test_with_openpilot_switched_off(self):
    """carState is not valid then, the body's CAN is on bus 1"""
    from openpilot.cereal import messaging
    with tempfile.TemporaryDirectory() as root:
      for bus, shown in ((1, True), (0, False)):
        snapshot = server.Snapshot(root, 1.52, True)
        event = messaging.new_message("can", 2)
        for frame, address, data in zip(event.can, (0x35, 0x125), ((7 << 192).to_bytes(32, "little"), ((-3000 & 0xFFFF) << 24).to_bytes(16, "little")), strict=True):
          frame.address, frame.src, frame.dat = address, bus, data
        snapshot.auto_park.message(event.to_bytes())
        out = json.loads(snapshot.update(Sm(), event.logMonoTime / 1e9))
        self.assertFalse(out["live"])
        self.assertEqual(out.get("park", {}).get("wheel"), -300 if shown else None)


class TestSpaces(unittest.TestCase):
  """A row of cars beside us that the radar in the front corner looks along, as we drive by"""
  @staticmethod
  def drive(cars, side=1, way=16.0, face=3.4, wall=8.4, speed=1.0):
    from openpilot.system.mapweb import spaces as module
    found, t = module.Spaces(), 10.0
    for step in range(round(way / speed * 20)):
      t += 0.05
      found.move(t, speed, 0.0)
      ox, oy = found.x + module.CORNER[0], module.CORNER[1]
      ranges = [0] * 20
      for a in module.ANGLES:
        hits = [(wall - oy) / math.cos(a)]
        for lo, hi in cars:
          x = ox + (face - oy) * math.tan(a)
          if lo <= x <= hi:
            hits.append((face - oy) / math.cos(a))
          elif ox < lo and face < oy + (lo - ox) / math.tan(a) < wall:
            hits.append((lo - ox) / math.sin(a))
        ranges.append(min(round(min(hits) * 100), 65535))
      for part in range(8):
        data = bytearray(32)
        for offset, value in zip(module.OFFSETS, ranges[part * 7:part * 7 + 7], strict=True):
          struct.pack_into("<H", data, offset, value)
        found.scan(side, part, bytes(data))
    return found

  def test_finds_the_space_and_where_to_stop(self):
    cars = [(4.0, 6.0), (6.5, 8.5), (11.3, 13.3), (13.8, 15.8), (16.3, 18.3)]  # 2.8 m free around 9.9
    for side in (1, -1):
      shown = self.drive(cars, side, way=12.0).show()
      self.assertEqual((shown["side"], len(shown["free"]), shown["best"]), (side, 1, 0))
      lo, hi = shown["free"][0]
      self.assertAlmostEqual(lo, 8.5 - 12, delta=0.35)
      self.assertAlmostEqual(hi, 11.3 - 12, delta=0.35)
      self.assertAlmostEqual(shown["go"], 9.9 - 12 + 3.5, delta=0.3)

  def test_mark_for_the_creeping_search(self):
    cars = [(4.0, 6.0), (6.5, 8.5), (11.3, 13.3), (13.8, 15.8), (16.3, 18.3)]
    for side in (1, -1):
      found = self.drive(cars, side, way=9.0)
      go = found.ahead()
      self.assertAlmostEqual(go, 9.9 - 9.0 + 3.5, delta=0.35)
      found.scans.clear()  # the picture is gone: it stays for two metres, by the wheels
      for _ in range(20):
        found.move(found.t + 0.05, 1.0, 0.0)
      self.assertAlmostEqual(found.ahead(), go - 1.0, delta=0.01)
      for _ in range(30):
        found.move(found.t + 0.05, 1.0, 0.0)
      self.assertIsNone(found.ahead())
    self.assertIsNone(self.drive(cars, way=13.4).ahead())  # behind us already

  def test_nothing_in_a_full_row_or_without_one(self):
    full = [(4.0 + 2.5 * i, 6.0 + 2.5 * i) for i in range(8)]
    self.assertEqual(self.drive(full).show()["free"], [])
    self.assertIsNone(self.drive([], wall=30.0).show())

  def test_forgets_when_we_are_fast_or_data_is_missing(self):
    cars = [(4.0, 6.0), (6.5, 8.5), (11.3, 13.3), (13.8, 15.8)]
    for t, speed in ((0.05, 9.0), (2.0, 1.0)):
      found = self.drive(cars)
      found.move(found.t + t, speed, 0.0)
      self.assertIsNone(found.show())


class TestGuide(unittest.TestCase):
  """From the phone to the order for the steering, see test_park_guide.py for the parking itself"""
  def test_press_to_order(self):
    with tempfile.TemporaryDirectory() as root:
      snapshot, trip, now = server.Snapshot(root, 1.52, True), server.Trip(Params()), time.monotonic()
      trip.park_button, trip.guide = snapshot.park_button, snapshot.guide
      snapshot.guide.RESULT = root + "/result"
      car = car_state()
      car.vEgo, car.gearShifter = 0.0, "drive"
      def look():
        nonlocal now
        now += 0.05
        snapshot.spaces.spaces.move(now, 0.0, 0.0)
        return json.loads(snapshot.update(Sm(carState=car), now))
      self.assertNotIn("guide", look())
      answer = trip.handle("/guide", {"side": "left"})
      out = look()
      self.assertEqual((out["guide"]["stage"], out["guide"]["id"]), ("ahead", answer["id"]))
      self.assertNotIn("park", out)
      self.assertEqual((snapshot.park_order["steer"], snapshot.park_order["stop"]), (True, True))
      self.assertLess(snapshot.park_order["angle"], -200)  # the front swings out to the right first
      trip.handle("/guide", {"side": ""})
      self.assertEqual(look()["guide"]["stage"], "end")
      self.assertFalse(snapshot.park_order["steer"])
      trip.handle("/guide", {"side": ""})
      self.assertNotIn("guide", look())
      with self.assertRaises(ValueError):
        trip.handle("/guide", {"side": "up"})

  def test_turning_from_the_yaw_sensor(self):
    from openpilot.cereal import messaging
    from openpilot.system.mapweb.spaces import SpacesFeed
    feed, t = SpacesFeed(), 10.0
    for seconds, speed, yaw in ((3.0, 0.0, 0.3), (9.0, 1.0, 10.3)):  # what it says while we stand is its error
      for _ in range(round(seconds * 100)):
        t += 0.01
        event = messaging.new_message("can", 3)
        event.logMonoTime = round(t * 1e9)
        raw = round(speed * 3.6 / 0.03125)
        wheels = (sum(raw << b for b in (64, 80, 96, 112))).to_bytes(24, "little")
        for frame, address, data in zip(event.can, (0xA0, 0x4A, 0x270), (wheels, (round((yaw + 163.84) / 0.005) << 64).to_bytes(32, "little"), bytes(32)), strict=True):
          frame.address, frame.src, frame.dat = address, 0, data
        feed.message(event.to_bytes())
    self.assertAlmostEqual(math.degrees(feed.spaces.heading), 90.0, delta=1.0)
    self.assertAlmostEqual(feed.spaces.x, 5.73, delta=0.1)
    self.assertAlmostEqual(feed.spaces.y, 5.73, delta=0.1)


class TestParkButton(unittest.TestCase):
  def setUp(self):
    self.button = server.ParkButton()
    self.id = self.button.press({"on": True})["id"]
    self.now = time.monotonic()

  def step(self, v=1.0, engaged=True, gas=False, go=None, blocked=False, later=0.0, way=0.0):
    return self.button.update(self.now + later, Obj(vEgo=v, gasPressed=gas), engaged, go, blocked, way)

  def test_what_stops_it_and_that_it_stays(self):
    for case, why in (({"go": 0.1}, "here"), ({"go": 0.5, "v": 0.0}, "here"), ({"blocked": True}, "blocked"), ({"later": 3.0}, "lost"), ({"way": 80.0}, "far")):
      self.setUp()
      self.assertEqual(self.step(go=3.0), {"id": self.id, "stop": None, "go": 3.0})
      self.assertEqual(self.step(**case)["stop"], why)
      self.assertEqual(self.step()["stop"], why)
      self.assertIsNone(self.step(gas=True))
      self.assertIsNone(self.step())

  def test_only_while_engaged_and_slow(self):
    for case in ({"engaged": False}, {"gas": True}, {"v": 8.0}):
      self.setUp()
      self.assertIsNone(self.step(**case))
    self.assertIsNone(self.button.update(self.now, None, True, None, False))

  def test_presses(self):
    self.assertEqual(self.button.press({"repeat": self.id})["id"], self.id)
    self.assertEqual(self.button.press({"repeat": self.id - 1})["id"], 0)
    self.button.press({"on": False})
    self.assertEqual(self.step()["stop"], "button")
    self.assertGreater(self.button.press({"on": True})["id"], self.id)
    self.assertIsNone(self.step()["stop"])
    with self.assertRaises(ValueError):
      self.button.press({"on": 1})


def packed(*fields):
  """Bytes of a frame from (start bit, length, value)"""
  raw = 0
  for start, size, value in fields:
    raw |= (int(value) & ((1 << size) - 1)) << start
  return raw.to_bytes(32, "little")


def line_frame(left, right, bend=0.0, quality=(3, 3)):
  """0x1B5 with both lines at these places in m from the camera, right positive"""
  fields = []
  for a, b, y, q in ((24, 64, left, quality[0]), (96, 128, right, quality[1])):
    fields += [(a, 3, q), (a + 5, 14, round(min(max(y, -2.0248), 2.0249) / 0.0039625)), (b, 16, round(bend / 1e-6))]
  return packed(*fields)


def paint_frame(left, right):
  """0x2A4 with (type, colour, quality) of the line at each side"""
  return int.from_bytes(packed(*((start + 4 * i, 4, value) for i, line in enumerate((left, right)) for start, value in zip((40, 48, 56), line, strict=True))), "little")


def vehicle_frame(*boxes):
  """0x2BA with (left edge, right edge, distance code)"""
  fields = []
  for i, (a, b, c) in enumerate(stock_camera.PLACES):
    left, right, code = boxes[i] if i < len(boxes) else (26.1, 26.1, 0)
    fields += [(a, 9, round((left + 25) * 10)), (b, 9, round((right + 25) * 10)), (c, 4, code)]
  return packed(*fields)


class TestBrakes(unittest.TestCase):
  def drive(self, brakes, speeds, start=0.0, us=15.0, oncoming=False):
    out = []
    for i, speed in enumerate(speeds):
      car = server.scene.Vehicle(20.0, 0.0, "lead", oncoming)
      out.append(brakes.update([car], [(20.0, 0.0, speed - us)], us, 0.0, start + i / 20))
    return out

  def test_lamps(self):
    brakes = server.Brakes()
    self.assertFalse(any(self.drive(brakes, [15.0] * 40)))
    slower = self.drive(brakes, [15.0 - 2.0 * i / 20 for i in range(40)], 2.0)
    self.assertFalse(slower[2])
    self.assertEqual(slower[20], [0])
    self.assertEqual(self.drive(brakes, [11.0] * 40, 4.0)[-1], [])
    self.assertEqual(self.drive(server.Brakes(), [0.0] * 20)[-1], [0])  # it stands
    self.assertFalse(any(self.drive(server.Brakes(), [15.0] * 10 + [9.0] * 20)))  # another car all at once
    self.assertFalse(any(self.drive(server.Brakes(), [-15.0] * 40, oncoming=True)))


class TestStockCamera(unittest.TestCase):
  def setUp(self):
    self.camera = stock_camera.StockCamera(1.52)

  def test_a_recorded_frame(self):
    left, right = stock_camera.read_lines(int.from_bytes(bytes.fromhex("dbd21263d32f00007b005bf5e33f2800890095fc" + "00" * 12), "little"))
    self.assertEqual((left[0], round(left[1], 2), right[0], round(right[1], 2)), (3, -1.41, 3, 2.02))
    self.assertAlmostEqual(left[3], 123e-6)

  def test_lines(self):
    self.camera.frame(10.0, stock_camera.LINES, line_frame(-1.6, 1.8))
    left, right = self.camera.lines(10.05, 10.0)
    self.assertEqual((left[0][0], left[0][-1], right[0][-1]), (-6.0, 40.0, 40.0))
    self.assertTrue(all(abs(y - 1.8) < 0.02 for y in left[1]))  # left positive, and moved over to openpilot's camera
    self.assertTrue(all(abs(y + 1.6) < 0.02 for y in right[1]))
    self.assertEqual(self.camera.lines(10.05, 30.0)[0][0][-1], 60.0)
    self.camera.frame(10.1, stock_camera.LINES, line_frame(-1.6, 1.8, bend=0.002))  # to the right
    self.assertLess(self.camera.lines(10.1, 10.0)[0][1][-1], 1.8 - 1.2)

  def test_how_the_lines_are_painted(self):
    paint = self.camera.paint
    self.assertEqual(paint.lines(10.0), [None, None])
    for i in range(60):  # a double yellow line that is mostly called white, and white dashes
      paint.frame(10 + i / 20, paint_frame((4 if i % 5 else 5, 2 if i % 4 == 0 else 1, 3), (0, 1, 3)))
    self.assertEqual(paint.lines(13.0), [("double", True), ("dashed", False)])
    paint.frame(13.0, paint_frame((1, 1, 3), (1, 1, 3)))  # one report changes nothing
    self.assertEqual(paint.lines(13.0), [("double", True), ("dashed", False)])
    for i in range(80):
      paint.frame(13 + i / 20, paint_frame((2, 0, 0), (1, 1, 3)))  # none at the left
    self.assertEqual(paint.lines(17.0), [None, ("solid", False)])
    self.assertEqual(paint.lines(19.0), [None, None])
    self.camera.frame(20.0, stock_camera.LINES, line_frame(-1.8, 1.4))
    self.camera.frame(20.05, stock_camera.LINES, line_frame(-0.1, 2.0))
    self.assertIsNone(paint.t)  # another lane

  def test_a_lost_line_goes_away(self):
    self.assertEqual(self.camera.lines(10.0, 10.0), [None, None])
    self.camera.frame(10.0, stock_camera.LINES, line_frame(-1.6, 1.8))
    self.camera.frame(10.5, stock_camera.LINES, line_frame(0, 1.8, quality=(0, 3)))
    self.assertEqual([line is None for line in self.camera.lines(10.6, 10.0)], [False, False])
    self.camera.frame(11.2, stock_camera.LINES, line_frame(0, 1.8, quality=(1, 3)))
    self.assertEqual([line is None for line in self.camera.lines(11.2, 10.0)], [True, False])
    self.assertEqual(self.camera.lines(13.0, 10.0), [None, None])

  def test_a_line_at_the_limit_comes_from_the_other_one(self):
    self.camera.frame(10.0, stock_camera.LINES, line_frame(-1.7, 1.8))
    self.camera.frame(10.05, stock_camera.LINES, line_frame(-0.9, 2.6))
    self.assertAlmostEqual(self.camera.lines(10.05, 10.0)[1][1][3], -2.4, delta=0.03)
    self.camera.frame(10.1, stock_camera.LINES, line_frame(-1.7, 2.6))  # nearer than the limit it would have been measured
    self.assertAlmostEqual(self.camera.lines(10.1, 10.0)[1][1][3], -1.82, delta=0.03)

  def follow(self, box, vehicle, frames, start=0):
    for i in range(start, start + frames):
      self.camera.frame(10 + i / 20, stock_camera.VEHICLES, vehicle_frame(box))
      out = self.camera.scooters([vehicle], 10 + i / 20)
    return out

  def box(self, d, lat, width, code):
    middle, half = math.degrees(math.atan2(-lat, d + 2)), math.degrees(math.atan2(width / 2, d + 2))
    return middle - half, middle + half, code

  def test_a_scooter_needs_half_a_second(self):
    self.assertEqual(self.follow(self.box(18, -2, 0.6, 2), (18.0, -2.0), 9), [])
    self.assertEqual(self.follow(self.box(18, -2, 0.6, 2), (18.0, -2.0), 1, 9), [0])
    self.assertEqual(self.follow((20.0, 21.0, 2), (18.0, -2.0), 30, 10), [0])  # not seen for a moment
    self.assertEqual(self.follow(self.box(18, -2, 1.8, 2), (18.0, -2.0), 30, 40), [])

  def test_what_is_not_a_scooter(self):
    for box, vehicle in ((self.box(18, -2, 1.8, 2), (18.0, -2.0)),    # a car
                         (self.box(18, -2, 1.25, 2), (18.0, -2.0)),   # undecided
                         (self.box(18, -2, 0.6, 7), (18.0, -2.0)),    # something else, much further away
                         (self.box(70, -2, 1.8, 7), (70.0, -2.0)),    # a car far away
                         (self.box(90, -2, 0.6, 9), (90.0, -2.0)),    # too far to tell
                         (self.box(-9, -2, 0.6, 1), (-9.0, -2.0)),    # behind us
                         ((23.0, 25.0, 1), (6.0, -3.5))):             # cut off at the edge
      self.camera = stock_camera.StockCamera(1.52)
      self.assertEqual(self.follow(box, vehicle, 40), [], (box, vehicle))

  def test_a_truck_or_bus(self):
    for width, large in ((2.5, [0]), (1.9, []), (2.15, []), (2.3, []), (6.0, [])):
      self.camera = stock_camera.StockCamera(1.52)
      self.assertEqual(self.follow(self.box(38, -2, width, 4), (38.0, -2.0), 24), [])
      self.assertEqual(self.camera.large, [])  # needs a second
      self.assertEqual(self.follow(self.box(38, -2, width, 4), (38.0, -2.0), 6, 24), [])
      self.assertEqual(self.camera.large, large, width)
    self.camera = stock_camera.StockCamera(1.52)
    self.follow(self.box(18, 0, 2.5, 2), (18.0, 0.0), 40)
    self.assertEqual(self.camera.large, [0])
    self.follow(self.box(18, 0, 1.8, 2), (18.0, 0.0), 40, 40)
    self.assertEqual(self.camera.large, [])
    self.follow(self.box(12, 3.5, 2.6, 1), (12.0, 3.5), 60, 200)  # beside our way: a car with its side
    self.assertEqual(self.camera.large, [])

  def test_far_away_and_remembered(self):
    self.assertEqual(self.follow(self.box(75, -2, 0.7, 7), (75.0, -2.0), 12), [0])
    self.camera.boxes = []
    self.assertEqual(self.camera.scooters([], 11.0), [])
    self.assertEqual(self.camera.scooters([(74.0, -2.0)], 11.6), [0])  # the radar lost it for a second
    self.assertEqual(self.camera.scooters([(74.0, -2.0)], 14.0), [])   # too long, may be another one

  def test_one_box_belongs_to_one_vehicle(self):
    vehicles = [(60.0, 0.0), (28.0, 0.0)]  # a car behind the scooter, both at one angle
    for i in range(20):
      self.camera.frame(10 + i / 20, stock_camera.VEHICLES, vehicle_frame(self.box(28, 0, 0.7, 3)))
      out = self.camera.scooters(vehicles, 10 + i / 20)
    self.assertEqual((out, self.camera.widths(vehicles)[0]), ([1], None))
    self.camera.frame(12, stock_camera.VEHICLES, vehicle_frame(self.box(28, 0, 0.7, 3), self.box(28, 0.2, 1.8, 3)))
    self.assertEqual(self.camera.widths([(28.0, 0.0)]), [None])  # two boxes at one vehicle

  def test_one_frame_counts_once(self):
    self.camera.frame(10.0, stock_camera.VEHICLES, vehicle_frame(self.box(18, -2, 0.6, 2)))
    for i in range(20):
      out = self.camera.scooters([(18.0, -2.0)], 10 + i / 200)
    self.assertEqual(out, [])

  def objects(self, *found):
    """Two objects a frame: (number, forward, left, kind)"""
    raw = 0
    for i, (number, d, lat, kind) in enumerate(found):
      raw |= (35 << 24 | number << 44 | kind << 60 | round(d / 0.05) << 64 | round((lat + 102.4) / 0.05) << 78) << 128 * i
    return raw.to_bytes(32, "little")

  def test_what_the_cars_camera_calls_a_scooter(self):
    vehicles = [(20.0, -2.0, "front"), (40.0, 0.0, "front"), (30.0, 3.5, "front")]
    for i in range(6):
      self.camera.frame(10 + i / 8, 0x181, self.objects((5, 22.0, -2.3, 3), (6, 37.0, 0.2, 2)))
      self.camera.frame(10 + i / 8, 0x182, self.objects((7, 30.0, 3.5, 1), (8, 20.0, 2.0, 3)))  # a kind we do not use, and one that nobody has
      out = [self.camera.scooters(vehicles, 10 + i / 8 + k / 20) for k in range(2)]
      self.assertEqual(out, [[0] if i >= 2 else []] * 2)
    self.assertEqual(self.camera.kinds.now(), ["scooter", "car", None])
    self.assertEqual(self.camera.kinds.unknown()[0][2], 31.7)  # the picture is asked only for the third

  def test_a_scooter_that_we_pass_stays_one(self):
    shown = []
    for i in range(500):
      d, now = 40.0 - 0.15 * i, 10 + i / 20
      if d > 1 and i % 3 == 0:
        self.camera.frame(now, 0x180, self.objects((5, d + 2, -2.5, 3)))
      vehicles = [] if 262 < i < 270 else [(d if d > 0 else d - 2.0, -2.5, "corner")]
      out = self.camera.scooters(vehicles, now)
      if vehicles:
        shown.append(bool(out))
    self.assertTrue(6 <= shown.index(True) <= 9 and all(shown[9:]))
    self.camera.kinds.targets[-1].picture = "car"  # the picture of the C4 goes first
    self.assertEqual(self.camera.scooters([(-37.0, -2.5)], 35.05), [])

  def test_old_objects_and_the_other_0x180(self):
    self.camera.frame(10.0, 0x180, self.objects((5, 20.0, -2.0, 3)))
    self.assertEqual(self.camera.told([(20.0, -2.0)], 10.1), ["scooter"])
    self.assertEqual(self.camera.told([(20.0, -2.0)], 10.5), [None])
    self.assertEqual(self.camera.told([(-20.0, -2.0)], 10.1), [None])

  def around(self, x, lat, vx, side, towards=False, speed=8.0, address=0x279, number=5):
    fields = ((24, 6, number), (49, 4, side), (64, 12, x / 0.1), (76, 11, (lat - 0.3) / 0.1), (87, 11, vx / 0.1), (128, 10, speed / 0.1),
              (138, 9, -180 if towards else 0))
    return sum((round(v) & (1 << size) - 1) << start for start, size, v in fields), address

  def pass_by(self, length, vx, towards, lat=3.4, kind=None):
    """The radars see the end of it that is nearer to us and take 2.2 m to its middle. Returns the kinds, and what is drawn against where it is"""
    self.camera = stock_camera.StockCamera(1.52)
    middle, out, off = (22.0 if vx < 0 else -22.0), [], []
    guess = None
    for i in range(300):
      now = 10 + i / 20
      middle += vx / 20
      ahead = middle > 0.0
      real = middle + (2.2 - length / 2) * (1 if ahead else -1)
      guess = real if guess is None else guess + vx / 20 + 0.25 * (real - guess - vx / 20)
      if abs(middle) > 40:
        break
      rear = ahead != towards  # its rear is what we see
      if i % 2 == 0:
        raw, address = self.around(guess, lat, vx, (7 if rear else 1), towards)
        self.camera.lengths.frame(now, address, raw)
      vehicles = [(guess - 2.1, lat, "corner")]
      if kind and i == 0:
        self.camera.kinds.update(vehicles, now)
        self.camera.kinds.targets[0].told = kind
      self.camera.scooters(vehicles, now)
      out.append(self.camera.kinds.now()[0])
      off.append(vehicles[0][0] + self.camera.shifts.get(0, 0.0) - (middle - length / 2))
    return out, off

  def test_the_length_of_what_goes_by(self):
    for vx, towards in ((-10.0, True), (3.0, False), (-4.0, False)):
      for length, kind in ((1.9, "scooter"), (4.4, "car"), (7.0, "car")):
        out, _ = self.pass_by(length, vx, towards)
        self.assertEqual((out[0], out[-1]), (None, kind), (vx, length))
    self.assertEqual(set(self.pass_by(1.9, 3.0, False, lat=0.5)[0]), {None})  # in our own lane nobody goes by

  def test_a_scooter_is_drawn_where_it_is(self):
    for vx, towards in ((-10.0, True), (3.0, False)):
      off = self.pass_by(1.9, vx, towards, kind="scooter")[1]
      self.assertLess(max(map(abs, off)), 1.3, vx)
      self.assertLess(abs(off[-1]), 0.3)
      plain = self.pass_by(1.9, vx, towards, kind="car")[1]  # nothing is moved for a car
      self.assertGreater(max(plain) - min(plain), 2.2)

  def test_the_least_sure_is_the_length(self):
    self.camera.kinds.update([(-10.0, 3.0)], 10.0)
    self.camera.kinds.pass_by(["scooter"])
    self.assertEqual(self.camera.kinds.now(), ["scooter"])
    self.camera.kinds.targets[0].told = "car"
    self.assertEqual(self.camera.kinds.now(), ["car"])

  def test_people_and_trucks(self):
    def frame(address, number, d, lat, kind, width, now):
      raw = int.from_bytes(self.objects((number, d, lat, kind)), "little") | round(width / 0.025) << 51
      self.camera.frame(now, address, raw.to_bytes(32, "little"))
    vehicles = [(30.0, 3.5, "front"), (40.0, -3.5, "front"), (10.0, -3.0, "corner")]
    for i in range(8):
      now = 10 + i / 8
      lengths = (8.5, 0, 8.5, 0, 1.2, 0, 1.2, 0, 1.2, 0)  # two objects a frame, the second of each is empty here
      self.camera.frame(now, 0x2BC, (sum(round(m / 0.05) << 24 + 8 * k for k, m in enumerate(lengths))).to_bytes(32, "little"))
      frame(0x180, 1, 30.0, 3.5, 1, 2.5, now)   # a truck
      frame(0x181, 2, 40.0, -3.5, 1, 1.7, now)  # as long, but as narrow as a car
      frame(0x182, 3, 20.0, -4.0, 5, 0.5, now)
      frame(0x183, 4, 11.0, -3.2, 5, 0.5, now)  # at the place of a vehicle: its rider
      frame(0x184, 5, 80.0, -4.0, 5, 0.5, now)  # far away
      self.assertEqual(self.camera.scooters(vehicles, now), [])
      self.assertEqual(self.camera.people(vehicles, now), [[20.0, -4.0]] if i >= 3 else [])
    self.assertEqual(self.camera.large, [0])
    self.assertEqual(self.camera.people(vehicles, now + 0.5), [])

  def test_a_scooter_by_its_echo(self):
    def run(rcs, v_rel, state=3, d=30.0, v_ego=15.0):
      camera = stock_camera.StockCamera(1.52)
      camera.echoes.own = v_ego, 0.0
      for i in range(12):
        fields = ((52, 3, state), (56, 8, rcs), (64, 12, d / 0.05), (76, 12, 2.0 / 0.05), (88, 14, v_rel / 0.01))
        camera.echoes.frame(10 + i / 10, 0x213, sum((round(v) & (1 << size) - 1) << 128 + start for start, size, v in fields))
        camera.scooters([(d, 2.0, "front")], 10 + i / 10)
      return camera.kinds.now()[0]
    self.assertEqual([run(r, 0.0) for r in (-9, -2, 1, 8)], ["scooter", None, None, "car"])
    self.assertEqual([run(r, 0.0, d=12.0) for r in (-10, -5, 2)], ["scooter", None, "car"])  # nearer everything is weaker
    self.assertIsNone(run(-9, -15.0))        # it stands
    self.assertIsNone(run(-9, 0.0, state=4))  # guessed
    self.assertIsNone(run(-9, 0.0, state=0))

  def test_what_drives_our_way_is_known_sooner(self):
    raw = lambda motion, speed, angle: 5 << 24 | motion << 58 | 200 << 64 | 34 << 76 | round(speed * 10) << 128 | (angle & 511) << 138
    for motion, speed, angle, wanted in ((2, 9.0, 5, 1), (1, 9.0, 5, 0), (2, 1.0, 5, 0), (2, 9.0, 178, 0)):
      camera = stock_camera.StockCamera(1.52)
      seen = []
      for i in range(4):
        camera.lengths.frame(10 + i / 10, 0x279, raw(motion, speed, angle))
        seen.append(len(camera.drives(10 + i / 10)))
      self.assertEqual(seen, [0, 0, wanted, wanted])
    point = Obj(radarSource="corner430", trackId=2105, dRel=17.9, yRel=3.7, vRel=-1.0, trackState=0)
    shown = []
    for driving in ((), [(17.9, 3.7)], [(17.9, -3.7)]):
      one = server.scene.VehicleFilter()
      shown.append([len(one.update([point], [], 10.0, 0.0, 10 + i / 20, 0.0, driving)[0]) for i in range(4)])
    self.assertEqual(shown, [[0] * 4, [1] * 4, [0] * 4])

  def test_other_messages_are_dropped_unread(self):
    self.camera.message(b"\x00" * 64)
    self.assertEqual(self.camera.seen, [None, None])

  def test_in_the_feed_only_when_asked_for(self):
    with tempfile.TemporaryDirectory() as root:
      log = []
      snapshot = server.Snapshot(root, 1.52, True, log.append)
      self.assertNotIn("camera", json.loads(snapshot.update(Sm(carState=car_state()), 10.0)))
      self.camera.frame(10.0, stock_camera.LINES, line_frame(-1.6, 1.8, quality=(3, 0)))
      snapshot.camera = self.camera
      out = json.loads(snapshot.update(Sm(carState=car_state()), 10.05))
      self.assertEqual((out["camera"]["scooters"], "lines" in out["camera"]), ([], False))  # it draws no lines
      snapshot.camera = mock.Mock(lines=mock.Mock(side_effect=ValueError), scooters=mock.Mock(side_effect=ValueError))  # the map goes on without it
      for t in (10.1, 10.15):
        out = json.loads(snapshot.update(Sm(carState=car_state()), t))
      self.assertEqual((out["speed"], "camera" in out, len(log)), (37, False, 1))


class Params(dict):
  def put(self, key, value, block=False):
    self[key] = json.loads(json.dumps(value))

  put_bool = put

  def get(self, key, default=None, return_default=False):
    return super().get(key, 0 if return_default else default)

  def get_bool(self, key):
    return bool(self.get(key))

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
    self.nav = mock.MagicMock(seen={"navInstruction": False}, valid={"navInstruction": True}, logMonoTime={"navInstruction": 9.5e9})
    self.turn = Obj(maneuverType="turn", maneuverModifier="left", maneuverDistance=99.6, maneuverPrimaryText="中正路\t二段\n", distanceRemaining=5200.0,
                    timeRemaining=600.0)
    self.nav.__getitem__.side_effect = lambda name: self.turn
    self.params = Params()
    self.http = server.Server(("127.0.0.1", 0), server.make_handler(self.feed, server.Trip(self.params), None, server.Guide(lambda: self.nav, lambda: 10.0)))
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

  def test_next_turn_for_the_head_unit(self):
    self.assertEqual(self.get("/nav.txt").read(), b"S\t2\n")
    self.nav.seen["navInstruction"] = True
    self.assertEqual(self.get("/nav.txt").read().decode(), "S\t1\nT\t1\t4\t0\t0\t中正路 二段左轉\nD\t100\t0\t100000\t1\n")
    nav = json.loads(self.get("/nav").read())
    self.assertEqual((nav["active"], nav["type"], nav["modifier"], nav["distance"], nav["remaining"]), (True, "turn", "left", 100, 5200))
    self.nav.logMonoTime["navInstruction"] = 6.5e9
    self.assertFalse(json.loads(self.get("/nav").read())["active"])
    self.nav.logMonoTime["navInstruction"], self.turn.maneuverDistance = 9.5e9, float("nan")
    self.assertFalse(json.loads(self.get("/nav").read())["active"])
    self.assertEqual(self.get("/nav", "example.com").status, 403)
    self.assertEqual(self.made, 0)

  def test_what_the_turn_says(self):
    for kind, modifier, road, expected in (("turn", "right", "中山路", "中山路右轉"), ("turn", "left", "從台江大道一段", "從台江大道一段左轉"), ("turn", "right", "往和順路", "右轉往和順路"),
                                           ("turn", "right", "6: 國姓, 草屯", "右轉往6: 國姓, 草屯"), ("turn", "right", "17", "17 號公路右轉"), ("turn", "right", "右轉", "右轉"),
                                           ("turn", "right", "", "右轉"), ("off ramp", "slight right", "新店交流道", "下匝道往新店交流道"), ("arrive", "left", "抵達目的地", "抵達目的地"),
                                           ("rotary", "right", "民生路一段", "進圓環往民生路一段"), ("", "", "左營路", "左營路"), ("turn", "uturn", "中山路", "中山路迴轉")):
      self.assertEqual(server.turn_text(kind, modifier, road), expected)

  def test_google_maps_of_the_phone(self):
    file = Path(self.enterContext(tempfile.TemporaryDirectory())) / "guide.json"
    self.enterContext(mock.patch.object(server.google_guide, "FILE", file))
    good = {"id": 1798518254418, "title": "50 公尺 · 向左轉進入測試路", "age": 0.2}
    self.params["Ev6GoogleGuide"] = 2
    answer = self.post("/google", good, Origin="http://192.168.1.108:8099")  # no Mapbox token needed
    self.assertEqual((answer.status, json.loads(answer.read())), (200, {"mode": 2}))
    self.assertEqual(json.loads(file.read_text())["title"], good["title"])
    file.unlink()
    for headers in ({"Origin": "http://example.com"}, {"Content-Type": "text/plain"}, {"Host": "example.com"}):
      self.assertEqual(self.post("/google", good, **headers).status, 403)
    for bad in ({}, [], good | {"title": 5}, good | {"title": "x" * 301}, good | {"id": "1"}, good | {"id": True}, good | {"age": -1}, good | {"age": None}):
      self.assertEqual(self.post("/google", bad).status, 400, bad)
    self.assertEqual(self.post("/google", b"x" * 5000).status, 400)
    self.assertFalse(file.exists())
    self.assertEqual(self.get("/google").status, 404)

  def test_settings(self):
    self.token.write_text("pk." + "a" * 40)
    ours = {"Origin": "http://192.168.1.108:8099"}
    self.assertEqual(json.loads(self.get("/config").read())["quick"].keys(), server.QUICK.keys())
    answer = self.post("/set", {"key": "SpeedLimitMode", "value": 2}, **ours)
    self.assertEqual((answer.status, json.loads(answer.read())["quick"]["SpeedLimitMode"]), (200, 2))
    for bad in ({}, {"key": "Ev6AngleServo", "value": 1}, {"key": "SpeedLimitMode", "value": 9}, {"key": "SpeedLimitMode", "value": True},
                {"key": "Ev6CutIn", "value": 1}, {"key": "Ev6CutIn", "value": None}, {"key": [], "value": 1}):
      self.assertEqual(self.post("/set", bad, **ours).status, 400, bad)
    self.assertEqual(self.post("/set", {"key": "Ev6AutoOvertake", "value": True}, **ours).status, 400)  # not without the hint
    self.assertEqual(self.post("/set", {"key": "Ev6OvertakeHint", "value": True}, **ours).status, 200)
    self.assertEqual(self.post("/set", {"key": "Ev6AutoOvertake", "value": True}, **ours).status, 200)
    self.assertTrue(self.params.get_bool("Ev6AutoOvertake"))
    self.assertEqual(self.post("/set", {"key": "Ev6CutIn", "value": True}, Origin="http://example.com").status, 403)

  def test_kinds_of_turns(self):
    for kind, modifier, expected in (("turn", "right", "2 4 0"), ("turn", "slight left", "1 3 0"), ("end of road", "sharp right", "2 5 0"),
                                     ("continue", "uturn", "1 6 0"), ("continue", "straight", "3 14 0"), ("new name", "slight right", "3 14 0"),
                                     ("off ramp", "slight right", "2 8 0"), ("fork", "left", "1 9 0"), ("merge", "slight left", "1 10 0"),
                                     ("roundabout", "right", "2 13 90"), ("rotary", "straight", "2 13 180"), ("roundabout", "left", "2 13 270"),
                                     ("arrive", "", "3 19 0"), ("", "", "3 14 0"), ("something new", "left", "1 4 0")):
      line = server.tbt_lines(kind, modifier, 50.0, "")[1]
      self.assertEqual(line.split("\t")[1:4], expected.split(), (kind, modifier))

  def test_vision_page(self):
    page = self.get("/tesla").read().decode()
    self.assertIn('src="/three.js"', page)
    self.assertIn('src:"/plan"', page)
    self.assertIn('id="full"', page)  # full screen is lost on the way from the other page
    self.assertIn(b"SPDX-License-Identifier: MIT", self.get("/three.js").read()[:200])
    self.assertEqual(self.get("/").read().decode(), page)
    self.assertIn("mapbox-gl", self.get("/plan").read().decode())
    self.assertEqual(self.made, 0)

  def test_the_picture_goes_before_the_stock_camera(self):
    snapshot, camera = server.Snapshot("/nonexistent", 1.52, True), stock_camera.StockCamera(1.52)
    vehicles = [(20, 0), (30, 3), (40, -3)]

    def drive(start):
      for k in range(140):
        t = start + k / 20
        if k % 20 == 19 and snapshot.recogniser is not None and snapshot.recogniser.on:
          snapshot.recogniser.results.append((t - 0.9, [["car", 0.9, -2.4, 2.4, 21.5], ["large", 0.9, -7.9, -3.0, 31.6]]))
        snapshot.recognise(camera.kinds, t)
        camera.boxes, camera.boxes_at = [(-0.9, 0.9, 2), (3.5, 4.6, 4)], t  # scooters at the first and the last
        scooters = camera.scooters(vehicles, t)
      return scooters, camera.large
    self.assertEqual(drive(1.0), ([0, 2], []))
    told = []
    snapshot.recogniser = Obj(on=True, results=deque(), tell=lambda targets, now: told.append(targets))
    self.assertEqual(drive(8.0), ([2], [1]))  # nothing in the picture for the last one: the car's own camera decides
    self.assertEqual(told[-1], [])  # the car's own camera knows the last one
    snapshot.recogniser.on = False
    self.assertEqual(drive(15.0), ([0, 2], []))

  def test_the_stock_camera_is_read_only_for_the_vision_page(self):
    def until(value):
      deadline = time.monotonic() + 5
      while self.feed.watching != value and time.monotonic() < deadline:
        time.sleep(0.05)
      return self.feed.watching
    plain, vision = self.get("/feed?geo=1"), self.get("/feed?geo=1&camera=1")
    self.addCleanup(plain.close)
    vision.readline()
    self.assertEqual((self.feed.watching, self.feed.clients), (1, 2))
    vision.close()
    self.assertEqual(until(0), 0)
    self.assertEqual(self.feed.clients, 1)

  def test_car_model(self):
    data = self.get("/car").read()
    vertices, indices = (int.from_bytes(data[i:i + 4], "little") for i in (4, 8))
    self.assertEqual((data[:4], len(data)), (b"CAR1", 60 + 16 * vertices + 2 * indices))
    with mock.patch.object(server, "CAR_FILE", self.token):
      self.assertEqual(self.get("/car").status, 404)

  def test_a_model_for_the_other_cars(self):
    car = Path(self.token.parent) / "other.bin"
    good = b"CAR1" + (3).to_bytes(4, "little") + (3).to_bytes(4, "little") + bytes(48) + bytes(48) + b"\0\0\1\0\2\0"
    raw = {"Content-Type": "application/octet-stream"}
    with mock.patch.object(server, "OTHER_CAR_FILE", car):
      self.assertEqual(self.get("/othercar").status, 404)
      for bad in (b"glTF" + good[4:], good[:-1], good[:-2] + b"\3\0", good + b"\0\0", b"CAR1"):
        self.assertEqual(self.post("/othercar", bad, **raw).status, 400)
      for headers in (raw | {"Origin": "http://example.com"}, {}, raw | {"Host": "example.com", "Origin": "http://example.com"}):
        self.assertEqual(self.post("/othercar", good, **headers).status, 403)
      self.assertFalse(car.exists())
      self.assertEqual(self.post("/othercar", good, **raw).status, 200)
      self.assertEqual(self.get("/othercar").read(), good)
      self.assertEqual(self.post("/othercar", b"", **raw).status, 200)  # empty: the plain one again
      self.assertEqual(self.get("/othercar").status, 404)
    server.check_car(server.CAR_FILE.read_bytes())

  def test_several_models_with_who_made_them(self):
    car = server.CAR_FILE.read_bytes()

    def bundle(*models, tail=b""):
      head = json.dumps({"models": list(models)}).encode()
      return b"CAR2" + len(head).to_bytes(4, "little") + head + car * len(models) + tail
    one = {"kind": "car", "name": "車", "credit": "某人", "scale": 1, "bytes": len(car)}
    server.check_cars(car)
    server.check_cars(bundle(one, one | {"kind": "large", "scale": 2}))
    for bad in (bundle(), bundle(one, one), bundle(one | {"kind": "tank"}), bundle(one | {"scale": 0}), bundle(one | {"credit": 5}),
                bundle(one | {"name": "x" * 301}),
                bundle(one | {"bytes": len(car) - 1}), bundle(one, tail=b"x"), b"CAR2\xff\xff\xff\xff", b"CAR2\x02\0\0\0{}"):
      with self.assertRaises((ValueError, KeyError)):
        server.check_cars(bad)

  def test_mapbox_only_with_a_public_token(self):
    good = "pk." + "a1B-_." * 8
    for text, token in ((None, None), ("", None), ("sk." + "a" * 60, None), (good + '"<', None), (good + "\n", good)):
      if text is not None:
        self.token.write_text(text)
      self.assertEqual(json.loads(self.get("/config").read())["mapbox"], token)
      self.assertEqual("api.mapbox.com" in self.get("/").getheader("Content-Security-Policy"), token is not None)
      frames = "'none'" if token is None else "'self'"  # the vision page has the planning in a frame, no other web site may
      self.assertIn(f"frame-ancestors {frames}", self.get("/").getheader("Content-Security-Policy"))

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
    self.assertEqual(answer, {"trip": {"name": "家", "assist": 1, "offline": False}})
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


class TestVisionPage(unittest.TestCase):
  def test_vehicles_of_all_radars(self):
    from openpilot.cereal import messaging
    msg = messaging.new_message("allAround")
    msg.allAround.corner = True
    for v, (number, x, y, ahead, kind) in zip(msg.allAround.init("vehicles", 3), ((5, 22.1, 0.0, 9.0, 2), (6, -20.0, 3.4, 14.0, 3), (7, 12.0, -4.0, 0.0, 2)), strict=True):
      v.number, v.x, v.y, v.ahead, v.kind, v.sources, v.length, v.sure = number, x, y, ahead, kind, 6, 4.4, True
    errors = Obj(**dict.fromkeys(server.RADAR_ERRORS, False))
    sm = Sm(carState=car_state(), radarTracks=Obj(errors=errors, points=[], displayPoints=[]), allAround=msg.as_reader().allAround)
    with tempfile.TemporaryDirectory() as root:
      snapshot = server.Snapshot(root, 1.52, True)
      for i in range(12):
        sm.logMonoTime = dict.fromkeys(server.SERVICES, int((9.98 + i / 20) * 1e9))
        out = json.loads(snapshot.update(sm, 10.0 + i / 20))
    self.assertEqual((out["ids"], out["kinds"], out["still"]), ([5, 7, 6], ["sedan", "sedan", "scooter"], [0, 1, 0]))
    self.assertEqual(out["speeds"], [32, None, 50])
    self.assertEqual(len(out["vehicles"]), 3)


class TestFlow(unittest.TestCase):
  def test_where_they_go(self):
    def one(number, d, lat, ahead, still=False):
      return (number, d, lat, "sedan", False, still, ahead, None, False, False), Obj(number=number, ahead=ahead)
    found, vehicles = zip(one(1, -25.0, 3.4, 32.0), one(2, -25.0, 0.1, 32.0), one(3, 40.0, -3.4, 20.0), one(4, 30.0, 0.0, 25.5), one(5, -60.0, 3.4, 30.0),
                          one(6, 20.0, -5.0, 0.0, True), one(7, 50.0, 7.0, -25.0), one(8, 10.0, 3.4, math.nan), strict=True)
    found = (*found, (-1, 15.0, 0.0, None, False, False, None, None, False, True))  # of the model only
    self.assertEqual(server.flow(found, vehicles, 25.0), [[21.0, 1], [21.0, 0], [-15.0, 0], None, [15.0, 0], None, [-60.0, 0], None, None])


class TestRadarPicture(unittest.TestCase):
  def sm(self, age=0.1):
    from openpilot.cereal import messaging
    msg = messaging.new_message("allAround")
    msg.allAround.front = msg.allAround.corner = True
    cars = msg.allAround.init("vehicles", 2)
    for v, number in zip(cars, (5, 6), strict=True):
      v.number, v.x, v.y, v.ahead, v.kind, v.sources, v.length, v.sure = number, 20.0, 3.4, 15.0, 2, 3, 4.4, True
    cars[1].x = math.nan
    class SM(dict):
      seen, logMonoTime = {"allAround": True, "carState": True}, {"allAround": int((10.0 - age) * 1e9)}
    return SM(allAround=msg.as_reader().allAround, carState=Obj(vEgo=10.0, steeringAngleDeg=0.0))

  def test_what_the_page_gets(self):
    import numpy as np
    from openpilot.system.mapweb.spaces import SpacesFeed
    spaces = SpacesFeed().spaces
    spaces.scans.append((1.0, 1, 4.0, 0.95, np.array([[8.75, 4.0]])))
    picture = server.RadarPicture()
    out = json.loads(picture.show(self.sm(), spaces, 10.0))
    self.assertEqual(out["cars"], [[5, 20.0, 3.4, 15.0, 0.0, 3, 2, 4.4, 1]])
    self.assertEqual((out["dots"], out["on"], out["v"]), ([[5.0, 4.0]], 3, 10.0))
    self.assertEqual(json.loads(picture.show(self.sm(), spaces, 10.0))["dots"], [])  # each scan once
    self.assertEqual(picture.show(self.sm(age=1.0), spaces, 10.0), b"")

  def test_the_page_loads_nothing_from_outside(self):
    page = server.AROUND_PAGE.read_text()
    self.assertNotIn("https://", page)
    self.assertIn("/around/feed", page)


if __name__ == "__main__":
  unittest.main()
