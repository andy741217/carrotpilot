"""Offline tests for the automatic turn signals of a route (selfdrive/car/nav_signal.py)."""
import json
import re
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai.values import CAR, DBC, Bus
from openpilot.cereal import custom
from openpilot.selfdrive.car import nav_signal
from openpilot.selfdrive.car.nav_signal import SPAS1, SPAS2, NavSignal, Settings, TurnWish, spas_frame, stalk_checksum

Gear = structs.CarState.GearShifter
OFF = (False, False)


def stalk(side=None):
  data = bytearray(8)
  data[3] = 0x40 if side == "left" else 0
  data[4] = 0x01 if side == "right" else 0
  data[0] = stalk_checksum(data[1:])
  return bytes(data)


def car_params(kick=True, car=CAR.KIA_EV6):
  return Obj(carFingerprint=car, passive=False, safetyConfigs=[Obj(safetyParam=32768 if kick else 0)])


class Drive:
  """A car with its parking ECU, stalk and lamps, and card's loop around the signals"""
  def __init__(self, **kwargs):
    self.signal = NavSignal(car_params(**kwargs), self.note)
    self.signal.enabled = True
    self.log, self.now, self.count = [], 100.0, 0
    self.speed, self.angle, self.gear, self.active, self.assist = 10.0, 0.0, Gear.drive, True, "slow"
    self.maneuver = None  # [distance, type, modifier]
    self.stalk, self.latched, self.works, self.spas, self.stalk_works = None, None, True, True, True
    self.errors, self.bus_off, self.lit_until, self.sent, self.hazard = 0, 0, {"left": 0.0, "right": 0.0}, None, False
    self.parks, self.parks_signal = 0, 0  # state of SPAS1 while the car parks by itself, and its turn signal
    self.seen = []  # carState's blinkers
    self.run(0.5)

  def note(self, text):
    self.log.append(text)

  def step(self):
    self.now += 0.01
    self.count += 1
    frames = []
    if self.count % 2 == 0 and self.spas:
      for address in (SPAS1, SPAS2):
        data = bytearray(spas_frame(address).dat)
        data[2] = self.count // 2 % 256
        data[11 if address == SPAS1 else 16] = (self.parks or 3) << 2 if address == SPAS1 else self.parks_signal << 5
        data[:2] = nav_signal.hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
        frames.append((address, bytes(data), 0))
    if self.count % 5 == 0 and self.stalk_works:
      frames.append((0x3C1, stalk(self.stalk), 0))
    if self.stalk:
      self.latched = self.stalk
    blink = self.now % 0.8 < 0.4
    lamp = {side: blink and (self.hazard or self.latched == side or self.now < self.lit_until[side]) for side in ("left", "right")}
    frames.append((0x413, bytes([0, 0, lamp["left"] * 0x10 | lamp["right"] * 0x40, 0, 0, 0, 0, 0]), 0))
    for side in lamp:  # update_blinker_from_lamp
      self.__dict__.setdefault("counts", {"left": 0, "right": 0})
      self.counts[side] = 50 if lamp[side] else max(self.counts[side] - 1, 0)
    CS = Obj(leftBlinker=self.counts["left"] > 0, rightBlinker=self.counts["right"] > 0, vEgo=self.speed, standstill=self.speed == 0,
             steeringAngleDeg=self.angle, gearShifter=self.gear, canValid=True)
    self.signal.observe([(0, frames)], CS, self.now)
    self.seen.append((CS.leftBlinker, CS.rightBlinker))

    state = Obj(totalErrorCnt=self.errors, busOffCnt=self.bus_off)
    nav = None
    if self.maneuver:
      self.maneuver[0] -= self.speed * 0.01
      nav = Obj(maneuverDistance=self.maneuver[0], maneuverType=self.maneuver[1], maneuverModifier=self.maneuver[2],
                allManeuvers=[Obj(type=self.assist, modifier="90")] if self.assist else [])

    class Sm(dict):
      seen = {"navInstruction": nav is not None, "pandaStates": True}
      alive = valid = seen
      logMonoTime = {"navInstruction": int((self.now - 0.01) * 1e9)}
    sm = Sm(navInstruction=nav, pandaStates=[Obj(canState0=state, canState1=Obj(totalErrorCnt=5, busOffCnt=0), canState2=Obj(totalErrorCnt=0, busOffCnt=0))])
    out = self.signal.update(CS, Obj(enabled=self.active, latActive=self.active), sm, self.now)
    self.sent = None
    for frame in out:
      if frame.address == SPAS2:
        self.sent = {3: "left", 4: "right"}[frame.dat[16] >> 5]
        if self.works:
          self.lit_until[self.sent] = self.now + 0.4
    return self.sent

  def run(self, seconds):
    sent = []
    for _ in range(round(seconds * 100)):
      sent.append(self.step())
    return sent


class TestNavSignal(unittest.TestCase):
  def test_the_frames_are_those_of_the_dbc(self):
    packer = CANPacker(DBC[CAR.KIA_EV6][Bus.pt])
    for side, value in (("left", 3), ("right", 4)):
      for address, name, values in ((SPAS1, "SPAS1", {}), (SPAS2, "SPAS2", {"BLINKER_CONTROL": value})):
        _, expected, bus = packer.make_can_msg(name, 0, values)
        data = bytearray(next(f.dat for f in nav_signal.FRAMES[side] if f.address == address))
        data[2] = expected[2]  # the packer counts
        data[:2] = nav_signal.hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
        self.assertEqual((bytes(data), bus), (bytes(expected), 0))

  def test_from_100_m_until_the_turn_is_done(self):
    for modifier, side, angle in (("left", "left", 200.0), ("sharp right", "right", -200.0)):
      drive = Drive()
      drive.maneuver = [150.0, "turn", modifier]
      self.assertEqual(set(drive.run(4.9)), {None})
      self.assertEqual(set(drive.run(0.3)[-10:]), {side})  # 98 m
      self.assertEqual(set(drive.run(9)), {side})
      drive.angle = angle
      drive.maneuver = [400.0, "turn", "right"]  # navd goes on in the middle of the turn
      self.assertEqual(set(drive.run(2)), {side})
      drive.angle = 5.0
      self.assertEqual(set(drive.run(3)[1:]), {None})
      self.assertEqual(set(drive.seen), {OFF})  # carState: never a go-ahead for a lane change or a turn
      self.assertEqual(len(drive.log), 2)

  def test_the_signal_that_is_told(self):
    drive = Drive()
    drive.maneuver = [90.0, "turn", "right"]
    drive.speed = 1.0
    self.assertEqual(drive.signal.showing(), "")
    drive.run(2)
    self.assertEqual(drive.signal.showing(), "right")
    self.assertEqual(bytes(drive.signal.message().customReservedRawData1), b"right")  # card sends it
    drive.stalk = "left"
    drive.run(0.2)
    self.assertEqual(drive.signal.showing(), "")
    drive = Drive()
    drive.works = False  # dark lamps are no signal
    drive.maneuver = [90.0, "turn", "right"]
    drive.run(1)
    self.assertEqual((drive.sent, drive.signal.showing()), ("right", ""))
    drive = Drive()
    drive.gear, drive.active, drive.speed, drive.signal.test = Gear.park, False, 0.0, "left"
    drive.run(3)
    self.assertEqual((drive.sent, drive.signal.showing()), ("left", ""))

  def test_waiting_at_the_light(self):
    drive = Drive()
    drive.maneuver = [60.0, "turn", "left"]
    drive.speed = 0.0
    self.assertEqual(set(drive.run(60)[1:]), {"left"})
    self.assertEqual(set(drive.seen), {OFF})

  def test_only_for_real_turns_with_the_modes_that_act(self):
    for assist, kind, modifier, active, gear, enabled in (("", "turn", "left", True, Gear.drive, True), ("slow", "turn", "straight", True, Gear.drive, True),
                                                          ("slow", "fork", "left", True, Gear.drive, True), ("slow", "arrive", "right", True, Gear.drive, True),
                                                          ("slow", "turn", "left", False, Gear.drive, True), ("slow", "turn", "left", True, Gear.reverse, True),
                                                          ("slow", "turn", "left", True, Gear.drive, False)):
      drive = Drive()
      drive.assist, drive.active, drive.gear, drive.signal.enabled = assist, active, gear, enabled
      drive.maneuver = [90.0, kind, modifier]
      self.assertEqual(set(drive.run(3)), {None}, (assist, kind, modifier, active))

  def test_the_stalk_wins(self):
    for side in ("left", "right"):
      drive = Drive()
      drive.maneuver = [90.0, "turn", "left"]
      drive.speed = 3.0
      drive.run(3)
      self.assertEqual(drive.sent, "left")
      drive.stalk, start = side, len(drive.seen)
      drive.run(0.1)
      self.assertIsNone(drive.sent)
      drive.run(0.4)
      drive.stalk = None
      self.assertEqual(set(drive.run(8)), {None})  # not again for this turn
      seen = drive.seen[start + 200:]
      self.assertEqual(set(seen), {(side == "left", side == "right")})  # now it is the driver's, also in carState
      wrong = (side != "left", side != "right")
      self.assertNotIn(wrong, drive.seen)

  def test_a_lane_change_before_does_not_count(self):
    drive = Drive()
    drive.maneuver = [300.0, "turn", "left"]
    drive.stalk = "right"
    drive.run(0.5)
    self.assertIn((False, True), drive.seen)
    drive.stalk = drive.latched = None
    drive.run(19)
    self.assertIsNone(drive.sent)
    drive.run(2)
    self.assertEqual(drive.sent, "left")

  def test_the_driver_signals_already(self):
    drive = Drive()
    drive.maneuver = [120.0, "turn", "left"]
    drive.stalk = "left"
    drive.run(0.3)
    drive.stalk = None
    self.assertEqual(set(drive.run(8)), {None})
    self.assertEqual(drive.seen[-1], (True, False))

  def test_two_turns_in_a_row(self):
    drive = Drive()
    drive.maneuver = [50.0, "turn", "left"]
    drive.run(4)
    drive.angle, drive.maneuver = 200.0, [60.0, "turn", "right"]
    drive.run(1)
    self.assertEqual(drive.sent, "left")
    drive.angle = 0.0
    sent = drive.run(3)
    self.assertEqual(sent[-1], "right")
    self.assertGreater(sent.count(None), 50)  # first dark
    self.assertEqual(set(drive.seen), {OFF})

  def test_missed_turn_and_lost_route(self):
    drive = Drive()
    drive.maneuver = [50.0, "turn", "left"]
    drive.run(4)
    drive.maneuver = [500.0, "turn", "left"]  # straight on, a new route
    self.assertEqual(set(drive.run(1)[1:]), {None})
    drive.maneuver = [50.0, "turn", "left"]
    drive.run(4)
    drive.maneuver = None
    self.assertEqual(set(drive.run(1)[1:]), {None})

  def test_no_sending_without_the_ecu_the_stalk_or_another_car(self):
    for change in ("spas", "stalk_works"):
      drive = Drive()
      drive.maneuver = [90.0, "turn", "left"]
      drive.speed = 1.0
      drive.run(2)
      self.assertEqual(drive.sent, "left")
      setattr(drive, change, False)
      self.assertEqual(set(drive.run(2)[50:]), {None}, change)
    for other in ({"kick": False}, {"car": CAR.HYUNDAI_IONIQ_5}):
      drive = Drive(**other)
      drive.maneuver = [90.0, "turn", "left"]
      self.assertEqual(set(drive.run(2)), {None})

  def test_errors_on_the_bus_end_it_for_the_drive(self):
    for name, value in (("errors", 21), ("bus_off", 1)):
      drive = Drive()
      drive.maneuver = [90.0, "turn", "left"]
      drive.run(1)
      setattr(drive, name, value)
      self.assertEqual(set(drive.run(1)[1:]), {None})
      drive.maneuver = [90.0, "turn", "right"]
      self.assertEqual(set(drive.run(2)), {None})
      self.assertIn("CAN errors", drive.log[-1])

  def test_no_light(self):
    drive = Drive()
    drive.works = False
    for modifier, expected in (("left", "left"), ("right", "right"), ("left", None)):
      drive.maneuver = [90.0, "turn", modifier]
      sent = drive.run(4)
      self.assertEqual(sent[100], expected)
      self.assertIsNone(sent[-1])

  def test_hazard_lights(self):
    drive = Drive()
    drive.maneuver = [90.0, "turn", "left"]
    drive.speed = 1.0
    drive.run(2)
    drive.hazard = True
    self.assertIsNone(drive.run(1.5)[-1])
    self.assertEqual(drive.seen[-1], (True, True))

  def test_in_park(self):
    drive = Drive()
    drive.gear, drive.active, drive.speed, drive.signal.enabled = Gear.park, False, 0.0, False
    for side in ("left", "right"):
      drive.signal.test = side
      sent = drive.run(8)
      self.assertAlmostEqual(sent.count(side), 600, delta=3)
      self.assertRegex(drive.signal.status, rf"{side} off after 6.0 s: test done, [78] flashes")
    drive.signal.test = "left"
    drive.run(1)
    drive.gear = Gear.drive
    self.assertIsNone(drive.run(0.1)[-1])
    drive.signal.test = "left"
    drive.run(0.1)
    self.assertEqual(drive.signal.status, "left: not started, only in P")

  def test_settings(self):
    class Params(dict):
      get_bool = dict.get
      put = dict.__setitem__
      remove = dict.pop
    params, signal = Params(Ev6NavSignal=True, Ev6NavSignalTest=2), NavSignal(car_params())
    signal.status = "ok"
    Settings(signal, params).update()
    self.assertEqual((signal.enabled, signal.test, params), (True, "right", {"Ev6NavSignal": True, "Ev6NavSignalStatus": "ok"}))
    keys = (Path(__file__).resolve().parents[2] / "openpilot/common/params_keys.h").read_text()
    self.assertRegex(keys, re.escape('{"Ev6NavSignal", {PERSISTENT | BACKUP, BOOL, "1"}}'))  # on by default since the owner tested the lamps in P

  def press(self, drive, side, number):
    drive.signal.phone = (side, number, drive.now)

  def hold(self, drive, seconds):
    """The page repeats"""
    sent = []
    for _ in range(round(seconds)):
      side, number, _ = drive.signal.phone
      drive.signal.phone = (side, number, drive.now)
      sent += drive.run(1)
    return sent

  def state(self, drive):
    return json.loads(bytes(drive.signal.state(drive.now).customReservedRawData2))

  def test_the_phone_makes_light_only(self):
    for active, gear in ((True, Gear.drive), (False, Gear.drive), (False, Gear.park)):
      drive = Drive()
      drive.signal.enabled = False  # the switch is for the route
      drive.active, drive.gear = active, gear
      drive.run(1)
      self.press(drive, "left", 1)
      self.assertEqual(set(self.hold(drive, 10)[1:]), {"left"})
      self.assertEqual(set(drive.seen), {OFF})  # no lane change
      self.assertEqual(drive.signal.showing(), "")  # and no turn
      state = self.state(drive)
      self.assertEqual((state["on"], state["by"], state["driver"], state["auto"]), ("left", "phone", "", ["off"]))
      self.press(drive, "", 2)
      self.assertEqual(set(drive.run(2)[1:]), {None})
      self.assertEqual(set(drive.seen), {OFF})

  def test_nothing_while_the_car_parks_by_itself(self):
    """Its steering and its turn signals go out in the same messages as ours"""
    for parks, lamp in ((5, 0), (4, 0), (5, 3), (0, 4)):
      drive = Drive()
      drive.active = False
      drive.parks, drive.parks_signal = parks, lamp
      drive.run(1)
      self.press(drive, "left", 1)
      self.assertEqual(set(self.hold(drive, 5)), {None})
      drive = Drive()  # and what is on goes off
      self.press(drive, "left", 1)
      self.assertEqual(self.hold(drive, 3)[-1], "left")
      drive.parks, drive.parks_signal = parks, lamp
      self.assertEqual(set(drive.run(1)[3:]), {None})
      self.assertIn("the car parks", drive.log[-1])

  def test_other_states_of_the_parking_ecu_are_no_parking(self):
    """It says 2 at speed, and its turn signal can repeat ours"""
    for parks, lamp in ((2, 0), (1, 0), (7, 0), (0, 4)):
      drive = Drive()
      drive.maneuver = [110.0, "turn", "right"]
      self.assertIn("right", drive.run(3))
      drive.parks, drive.parks_signal = parks, lamp
      self.assertEqual(set(drive.run(4)), {"right"}, (parks, lamp))
      self.assertNotIn("the car parks", " ".join(drive.log))
    drive = Drive()
    drive.parks = 2
    drive.maneuver = [110.0, "turn", "right"]
    self.assertIn("right", drive.run(3))  # also starts

  def test_no_turn_with_the_phone_at_a_junction(self):
    drive = Drive()
    drive.maneuver = [90.0, "turn", "right"]
    drive.speed = 1.0
    drive.run(2)
    self.assertEqual((drive.signal.showing(), self.state(drive)["by"]), ("right", "nav"))
    self.press(drive, "right", 1)
    self.hold(drive, 1)
    self.assertEqual((drive.sent, drive.signal.showing(), self.state(drive)["by"]), ("right", "", "phone"))

  def test_the_phone_ends_the_signal_of_the_route(self):
    drive = Drive()
    drive.maneuver = [90.0, "turn", "right"]
    drive.speed = 1.0
    drive.run(2)
    self.press(drive, "", 1)
    self.assertEqual(set(drive.run(8)[1:]), {None})
    self.assertEqual(self.state(drive)["auto"], ["done"])

  def test_the_other_side(self):
    drive = Drive()
    drive.run(1)
    self.press(drive, "left", 1)
    self.hold(drive, 2)
    self.press(drive, "right", 2)
    sent = self.hold(drive, 4)
    self.assertEqual((sent[-1], "left" in sent[1:]), ("right", False))
    self.assertEqual(set(drive.seen), {OFF})

  def test_the_phone_is_gone(self):
    drive = Drive()
    drive.run(1)
    self.press(drive, "left", 1)
    sent = drive.run(5)
    self.assertEqual((sent[200], set(sent[310:])), ("left", {None}))
    drive.signal.phone = ("left", 2, drive.now - 4)  # what is left of it, read later
    self.assertEqual(set(drive.run(1)), {None})

  def test_the_phone_and_a_forgotten_press_or_the_stalk(self):
    drive = Drive()
    drive.run(1)
    self.press(drive, "left", 1)
    sent = self.hold(drive, 64)
    self.assertEqual((sent[5900], set(sent[6100:])), ("left", {None}))
    self.press(drive, "left", 2)
    self.hold(drive, 2)
    self.assertEqual(drive.sent, "left")
    drive.stalk = "right"
    self.hold(drive, 1)
    self.assertIsNone(drive.sent)
    drive.stalk = None
    self.assertEqual(set(self.hold(drive, 3)), {None})
    self.assertEqual(self.state(drive)["driver"], "right")

  def test_what_the_page_shows_about_the_route(self):
    drive = Drive()
    drive.maneuver = [250.0, "turn", "left"]
    drive.run(1)
    why, side, distance = self.state(drive)["auto"]
    self.assertEqual((why, side), ("wait", "left"))
    self.assertTrue(130 <= distance <= 145, distance)
    drive.maneuver = [200.0, "turn", "straight"]
    drive.run(0.1)
    self.assertEqual(self.state(drive)["auto"], ["none"])
    drive.maneuver = None
    drive.run(0.1)
    self.assertEqual(self.state(drive)["auto"], ["route"])
    drive.active = False
    drive.run(0.1)
    self.assertEqual(self.state(drive)["auto"], ["op"])

  def test_the_param_of_the_phone(self):
    for data, want in (({"side": "left", "id": 5, "time": 3.0}, ("left", 5, 3.0)), ({"side": "up", "id": 5, "time": 3.0}, ("", 5, 3.0)),
                       ({"side": []}, None), ("x", None)):
      values, signal = {"Ev6NavSignal": True, "Ev6PhoneSignal": data}, NavSignal(car_params())
      params = Obj(get=values.get, get_bool=values.get)
      nav_signal.Settings(signal, params).update()
      self.assertEqual((signal.phone, signal.enabled), (want, True))

  def test_an_error_never_reaches_card(self):
    drive = Drive()
    drive.maneuver = [90.0, "turn", "left"]
    drive.run(1)
    drive.signal.wish = None
    self.assertEqual(set(drive.run(2)), {None})
    self.assertEqual(sum("failed" in text for text in drive.log), 1)
    drive = Drive()
    drive.signal.bus = None
    self.assertEqual(set(drive.run(1)), {None})

  def test_wish_remembers_the_driver(self):
    wish = TurnWish()
    turn = (80.0, "turn", "left", 1, 90.0)
    self.assertEqual(wish.update(turn, 0.0, 1.0), "left")
    wish.finish()
    self.assertIsNone(wish.update(None, 0.0, 2.0))
    self.assertIsNone(wish.update((70.0, *turn[1:]), 0.0, 3.0))
    self.assertEqual(wish.update((95.0 + 30.0 - 26.0, "turn", "right", 1, 90.0), 0.0, 4.0), "right")

  def test_cluster_nav(self):
    def lamp(route=False, source="cruise", target=16.7, limit=False, v_ego=16.0, plan_alive=True):
      plan = custom.LongitudinalPlanSP.new_message(longitudinalPlanSource=source, vTarget=target)
      plan.speedLimit.resolver.speedLimitValid = limit
      sm = {"navInstruction": None, "longitudinalPlanSP": plan.as_reader()}
      alive = {"navInstruction": True, "longitudinalPlanSP": plan_alive}
      sm = type("Sm", (dict,), {"alive": alive, "valid": {"navInstruction": route, "longitudinalPlanSP": True}})(sm)
      return nav_signal.cluster_nav(sm, 60 / 3.6, v_ego)
    self.assertEqual(lamp(), (False, False))
    self.assertEqual(lamp(route=True), (True, False))
    self.assertEqual(lamp(limit=True), (True, False))
    self.assertEqual(lamp(limit=True, source="speedLimitAssist", target=13.9), (True, True))
    self.assertEqual(lamp(route=True, target=8.0), (True, True))                # slows for a turn of the route
    self.assertEqual(lamp(route=True, target=8.0, v_ego=5.0), (True, False))    # behind a slower car
    self.assertEqual(lamp(route=True, source="sccVision", target=8.0), (True, False))
    self.assertEqual(lamp(target=8.0), (False, False))                          # no route
    self.assertEqual(lamp(route=True, limit=True, plan_alive=False), (True, False))


class TestOvertake(unittest.TestCase):
  """The lamp of sunnypilot/selfdrive/controls/lib/auto_overtake.py"""
  def drive(self):
    drive = Drive()
    drive.speed, drive.signal.enabled = 28.0, False  # no need for the signals of the route
    return drive

  def state(self, drive):
    data = json.loads(bytes(drive.signal.state(drive.now).customReservedRawData2))
    return data["on"], data["by"], data["lit"]

  def test_on_and_off_and_hidden_from_car_state(self):
    drive = self.drive()
    self.assertEqual(self.state(drive), ("", "", 0))
    drive.signal.overtake = True
    self.assertTrue(all(side == "left" for side in drive.run(8)))
    self.assertEqual(self.state(drive), ("left", "overtake", 1))
    self.assertEqual(set(drive.seen), {OFF})
    self.assertEqual(drive.signal.showing(), "")  # no go-ahead for a turn
    drive.signal.overtake = False
    self.assertFalse(any(drive.run(2)))

  def test_the_stalk_ends_it(self):
    for side in ("left", "right"):
      drive = self.drive()
      drive.signal.overtake = True
      drive.run(3)
      drive.stalk = side
      drive.run(0.3)
      drive.stalk = None
      self.assertFalse(any(drive.run(4)))  # still asked for
      self.assertTrue(drive.seen[-1][side == "right"])

  def test_not_without_light_nor_while_op_is_off(self):
    drive = self.drive()
    drive.works, drive.signal.overtake = False, True
    drive.run(4)
    self.assertFalse(any(drive.run(4)))
    self.assertEqual(self.state(drive)[2], 0)
    drive = self.drive()
    drive.active, drive.signal.overtake = False, True
    self.assertFalse(any(drive.run(4)))


if __name__ == "__main__":
  unittest.main()
