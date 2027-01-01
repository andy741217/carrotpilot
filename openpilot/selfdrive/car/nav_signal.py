"""Turn signals for the turns of a route: on 100 m before the turn, off after it. For the EV6 with the ADAS harness.

The request goes out as the SPAS messages of the parking ECU, after Carrot's CanfdBlinkerKick. The panda sends ours only right behind the ECU's
own (panda/board/drivers/hyundai_spas.h). The ECU is never silenced or asked for anything.

A signal of ours is not the driver's go-ahead. carState shows it only once the driver uses the stalk, so it starts no lane change. In
the mode that also turns, it is the go-ahead for that turn at the junction (navigation/route_signal.py). The stalk always wins: ours
stops at once and does not come back for that turn.

The phone page has two buttons for the lamps as well. That is only light: no lane change and no turn, not even at a junction of the route. The
page has to repeat a press all the time, so the lamp goes off when the phone is gone.

The third that asks for it is the overtaking (sunnypilot/selfdrive/controls/lib/auto_overtake.py), which decides about the lane change itself.
"""
import functools
import json
import math
import time

import openpilot.cereal.messaging as messaging
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from openpilot.selfdrive.navigation.route import PASSED, SIDES, SLOW, TURN_KINDS, next_turn

PARAM, TEST_PARAM, STATUS_PARAM = "Ev6NavSignal", "Ev6NavSignalTest", "Ev6NavSignalStatus"
PHONE_PARAM = "Ev6PhoneSignal"  # {"side": "left", "right" or "", "id": one per press, "time": monotonic s of the last repeat}
BUS = 0
SPAS1, SPAS2, STALK, LAMPS = 0x165, 0x16A, 0x3C1, 0x413
SIZES = {SPAS1: 24, SPAS2: 32, STALK: 8, LAMPS: 8}
SIGNAL = {None: 0, "left": 3, "right": 4}
OTHER = {"left": "right", "right": "left"}

DISTANCE = 100.0           # m before the turn
NEXT_MANEUVER = 30.0       # m that the distance has to grow by for another maneuver of the same kind
STRAIGHT, UNWIND_TIME = 15.0, 8.0  # steering wheel deg, s: the signal stays on in the turn until the wheel is back
HOLD_TIME = 300.0          # s, a long wait at a light
STOCK_FRAMES, STOCK_AGE = 10, 0.1  # good frames in a row of the parking ECU, s
STANDBY = 3                # of SPAS1, in all frames of 27 drives without automatic parking
PARKS = (4, 5)             # asks for the steering wheel, turns it. Other states are no parking: 2 is "off at speed". On 2027-01-01 every signal went
                           # off after 1.1 s because anything but standby was taken for parking
STALK_AGE = 0.35           # s
NO_LAMP_TIME, NO_LAMP_LIMIT = 2.5, 2  # s without light, and how often until it gives up for this drive
NEW_ERRORS = 20            # CAN errors while signalling, more than this and it gives up for this drive
MASK_DARK, MASK_TIME = 0.3, 30.0  # s without light until the lamps count as the driver's again
TEST_TIME = 6.0            # s
PHONE_SILENCE, PHONE_TIME = 3.0, 60.0  # s without a repeat of the page, and the longest for one press


def supported(CP) -> bool:
  return bool(CP.carFingerprint == CAR.KIA_EV6 and not CP.passive and
              any(c.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK for c in CP.safetyConfigs))


def cluster_nav(sm, v_cruise: float, v_ego: float) -> tuple[bool, bool]:
  """For the NAV lamp of the EV6 cluster: (a route or a speed limit is known, one of them holds the speed). v_cruise, v_ego: m/s"""
  ready = sm.alive['navInstruction'] and sm.valid['navInstruction']
  if not (sm.alive['longitudinalPlanSP'] and sm.valid['longitudinalPlanSP']):
    return ready, False
  plan = sm['longitudinalPlanSP']
  source = plan.longitudinalPlanSource
  # The planner puts the speed for a turn of the route or the destination in place of the set speed, the source stays cruise
  slower = source in ('sccMap', 'speedLimitAssist') or (source == 'cruise' and ready and plan.vTarget < v_cruise - 0.5)
  # Behind a slower car it is that car which holds the speed
  return ready or plan.speedLimit.resolver.speedLimitValid, slower and v_ego > plan.vTarget - 1.0


def spas_frame(address, side=None) -> CanData:
  """The panda replaces the counter of SPAS2"""
  data = bytearray(SIZES[address])
  if address == SPAS2:
    data[16] = SIGNAL[side] << 5
  data[:2] = hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
  return CanData(address, bytes(data), BUS)


FRAMES = {side: [spas_frame(SPAS1), spas_frame(SPAS2, side)] for side in ("left", "right")}


def stalk_checksum(body) -> int:
  value = 0
  for byte in body:
    value ^= byte
    for _ in range(8):
      value = ((value << 1) ^ (0x1D if value & 0x80 else 0)) & 0xFF
  return value ^ 0x65


class Bus:
  """What the signals need from the raw CAN frames"""
  def __init__(self):
    self.stock = {SPAS1: [-math.inf, -1, 0], SPAS2: [-math.inf, -1, 0]}  # last seen, counter, good frames in a row
    self.stock_signal = 0
    self.states = (None, None)  # what SPAS1 and SPAS2 say about the parking, for the log
    self.parking = False  # the car parks by itself: its steering goes out in SPAS1, where ours is all zeros
    self.stalk, self.stalk_seen = None, -math.inf  # None: unknown, "": neutral, else the side
    self.presses = 0
    self.lamp, self.flashes = {"left": False, "right": False}, {"left": 0, "right": 0}

  def observe(self, can_list, now):
    for _, frames in can_list:
      for address, data, src in frames:
        if src != BUS or address not in SIZES or len(data) != SIZES[address]:
          continue
        if address in self.stock:
          self._spas(address, data, now)
        elif address == STALK:
          self._stalk(data, now)
        else:
          for side, bit in (("left", 0x10), ("right", 0x40)):
            on = bool(data[2] & bit)
            self.flashes[side] += on and not self.lamp[side]
            self.lamp[side] = on
    if now - self.stalk_seen > STALK_AGE:
      self.stalk = None

  def _spas(self, address, data, now):
    seen, counter, good = self.stock[address]
    if int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(address, None, data):
      self.stock[address] = [seen, counter, 0]
      return
    follows = now - seen < STOCK_AGE and data[2] == (counter + 1) % 256
    self.stock[address] = [now, data[2], min(good + 1, STOCK_FRAMES) if follows else 1]
    if address == SPAS2:
      self.stock_signal = data[16] >> 5
      self.states = self.states[0], data[15] & 7
    else:
      self.states = data[11] >> 2 & 7, self.states[1]
    self.parking = any(state in PARKS for state in self.states)

  def _stalk(self, data, now):
    if data[0] != stalk_checksum(data[1:]):
      return
    left, right = bool(data[3] & 0x40), bool(data[4] & 0x01)
    side = "left" if left and not right else "right" if right and not left else ""
    if side and side != self.stalk:
      self.presses += 1
    self.stalk, self.stalk_seen = side, now

  def alive(self, now) -> bool:
    return all(now - seen < STOCK_AGE for seen, _, _ in self.stock.values())

  def ready(self, now) -> bool:
    """The ECU sends as we know it, does not signal itself and does not park the car"""
    return self.alive(now) and all(good >= STOCK_FRAMES for _, _, good in self.stock.values()) and self.stock_signal == 0 and not self.parking


class TurnWish:
  """Which side the route wants signalled now"""
  def __init__(self):
    self.side = None
    self.last = None  # distance, kind, modifier of the maneuver before
    self.done = False  # nothing more for this maneuver
    self.unwind = None  # until when the wheel may take to come back

  def finish(self):
    """The driver took over, or it does not work here. Using the stalk far before the turn says nothing about the turn"""
    self.side = self.unwind = None
    self.done |= self.last is not None and self.last[0] <= DISTANCE

  def update(self, turn, angle, now) -> str | None:
    """turn: navigation.route.next_turn"""
    if turn is None or turn[3] < SLOW:
      self.side = self.unwind = None  # it may come back with the same maneuver
      return None
    distance, kind, modifier = turn[:3]
    if self.last is None or (kind, modifier) != self.last[1:] or distance > self.last[0] + NEXT_MANEUVER:
      self.done = False
      if self.side is not None and self.unwind is None:
        self.unwind = now + UNWIND_TIME
      self.last = (distance, kind, modifier)
    else:
      self.last = (min(distance, self.last[0]), kind, modifier)

    wanted = SIDES.get(modifier) if kind in TURN_KINDS and PASSED <= distance <= DISTANCE and not self.done else None
    if self.unwind is not None:
      if wanted == self.side:  # the next turn follows at once to the same side
        self.unwind = None
      elif now > self.unwind or abs(angle) < STRAIGHT:
        self.side = self.unwind = None
    elif self.side is None or wanted is None:
      self.side = wanted
    return self.side


class Mask:
  """Keeps our own signal out of carState"""
  def __init__(self):
    self.side, self.since, self.dark, self.driver, self.until = None, 0.0, None, None, 0.0

  def ours(self, side, now):
    self.side, self.since, self.dark, self.driver = side, now, None, None

  def update(self, CS, stalk, now):
    if self.driver is not None and now > self.until:
      self.side = self.driver = None
    if self.side is None or (CS.leftBlinker and CS.rightBlinker):  # nothing of ours, or the hazard lights
      return
    if stalk:
      self.driver, self.until = stalk, now + 1.5
    lit = CS.leftBlinker if self.side == "left" else CS.rightBlinker
    if self.driver is not None:  # his side counts, what is left of ours on the other side does not
      if self.driver != self.side:
        setattr(CS, f"{self.side}Blinker", False)
      return
    self.dark = None if lit else self.dark if self.dark is not None else now
    if (self.dark is not None and now - max(self.dark, self.since) > MASK_DARK) or now - self.since > MASK_TIME:
      self.side = None
      return
    setattr(CS, f"{self.side}Blinker", False)


class _Sm:
  """next_turn reads the speed from the messages, here it is ours"""
  def __init__(self, sm, CS):
    self.seen, self.alive, self.valid, self.logMonoTime = sm.seen, sm.alive, sm.valid, sm.logMonoTime
    self.sm, self.CS = sm, CS

  def __getitem__(self, name):
    return self.CS if name == "carState" else self.sm[name]


def contained(default):
  """An error here must never stop card, which steers and brakes: the signals are off for the rest of the drive instead"""
  def wrap(function):
    @functools.wraps(function)
    def run(self, *args):
      if self.supported:
        try:
          return function(self, *args)
        except Exception as e:
          self.supported, self.sending = False, None
          self.log(f"nav signal failed: {e!r}")
      return default()
    return run
  return wrap


class NavSignal:
  def __init__(self, CP, log=lambda text: None):
    self.supported = supported(CP)
    self.log = log
    self.enabled = False  # the driver's switch, from the thread that reads the params
    self.test = None  # side of a test that was asked for
    self.status = None  # result of the last test, for the same thread
    self.bus, self.wish, self.mask = Bus(), TurnWish(), Mask()
    self.sending, self.started, self.flashes, self.presses, self.errors = None, 0.0, 0, 0, 0
    self.testing, self.test_end = None, 0.0
    self.phone = None  # (side or "", id, time), from the thread that reads the params
    self.pushed, self.phone_id, self.phone_end = None, None, 0.0
    self.source = None  # who wants what we send: "nav", "phone", "overtake" or "test"
    self.overtake, self.refused = False, False  # openpilot wants to go left, and the driver or the car did not let us
    self.turn, self.drive = None, False
    self.failures, self.given_up = 0, False
    self.lamps = (False, False)

  @contained(lambda: None)
  def observe(self, can_list, CS, now):
    """Before carState goes out"""
    self.bus.observe(can_list, now)
    self.lamps = CS.leftBlinker, CS.rightBlinker
    if self.sending is not None:
      self.mask.ours(self.sending, now)
    self.mask.update(CS, self.bus.stalk, now)

  @staticmethod
  def can_errors(sm):
    """(errors, times off the bus) of all buses"""
    states = [getattr(p, f"canState{i}") for p in sm["pandaStates"] for i in range(3)] if sm.seen["pandaStates"] else []
    return sum(s.totalErrorCnt for s in states), sum(s.busOffCnt for s in states)

  def by_phone(self, pressed, now) -> str | None:
    """The side that the page wants now"""
    if self.phone is not None and self.phone[1] != self.phone_id:
      side, self.phone_id, seen = self.phone
      if self.testing is None and now - seen < PHONE_SILENCE:
        self.wish.finish()  # also ends the signal of the route
        if side != self.sending:
          self.stop("phone", now)
        self.pushed, self.phone_end = side or None, now + PHONE_TIME
    if pressed or self.phone is None or now - self.phone[2] > PHONE_SILENCE or now > self.phone_end or self.given_up:
      self.pushed = None
    return self.pushed

  def stop(self, reason, now):
    self.pushed = None
    if self.sending is None:
      return
    self.refused |= self.source == "overtake"  # until it is asked for anew
    text = f"nav signal {self.sending} off after {now - self.started:.1f} s: {reason}, {self.bus.flashes[self.sending] - self.flashes} flashes"
    self.log(text)
    if self.testing is not None:
      self.status = text.removeprefix("nav signal ")
    self.sending = self.testing = self.source = None

  @contained(list)
  def update(self, CS, CC, sm, now) -> list[CanData]:
    """The frames of this 100 Hz step. CS: after observe()"""
    errors = self.can_errors(sm)
    pressed = self.bus.presses != self.presses or bool(self.bus.stalk)
    self.presses = self.bus.presses

    parked = CS.gearShifter == structs.CarState.GearShifter.park and CS.standstill and CS.vEgo < 0.1 and not CC.enabled
    if self.test is not None:
      side, self.test = self.test, None
      if self.sending is None:
        why = ("" if parked else "only in P") or ("" if self.bus.ready(now) else "no parking ECU messages") or \
              ("" if self.bus.stalk == "" else "stalk not seen or not in the middle") or ("lamps are on" if any(self.lamps) else "") or \
              ("" if CS.canValid else "CAN not valid")
        if why:
          self.status = f"{side}: not started, {why}"
        else:
          self.testing, self.test_end = side, now + TEST_TIME

    phone = self.by_phone(pressed, now)
    self.turn, self.drive = None, CS.gearShifter == structs.CarState.GearShifter.drive and (CC.enabled or CC.latActive)
    if self.testing is not None:
      source, side = "test", self.testing if parked and now < self.test_end else None
      reason = "test done" if parked else "not in P"
    else:
      on = self.enabled and self.drive and CS.canValid and not self.given_up
      if pressed:
        self.wish.finish()  # the driver does it himself, or does not want it
      self.turn = next_turn(_Sm(sm, CS), now) if on else None
      source, side = "nav", self.wish.update(self.turn, CS.steeringAngleDeg, now)
      reason = "done" if on else "not active"
      self.refused = self.overtake and (self.refused or pressed)
      if side is None and self.overtake and not self.refused and self.drive and CS.canValid and not self.given_up:
        source, side = "overtake", "left"
      if phone is not None:
        source, side, reason = "phone", phone if CS.canValid else None, "phone"

    if self.sending is not None:
      opposite = self.lamps[1] if self.sending == "left" else self.lamps[0]
      unlit = self.bus.flashes[self.sending] == self.flashes and now - self.started > NO_LAMP_TIME
      if pressed or opposite or self.bus.stalk is None:
        self.wish.finish()
        self.stop("driver" if pressed else "other lamp" if opposite else "stalk not seen", now)
      elif errors[1] > self.errors[1] or errors[0] > self.errors[0] + NEW_ERRORS:
        self.given_up = True
        self.stop(f"CAN errors +{errors[0] - self.errors[0]}, bus off +{errors[1] - self.errors[1]}", now)
      elif unlit or now - self.started > HOLD_TIME or not self.bus.alive(now) or not CS.canValid:
        self.failures += unlit
        self.given_up |= self.failures >= NO_LAMP_LIMIT
        self.wish.finish()
        self.stop("no light" if unlit else "no parking ECU messages" if not self.bus.alive(now) else "CAN not valid" if not CS.canValid else "too long", now)
      elif self.bus.parking or self.bus.stock_signal not in (0, SIGNAL[self.sending]):  # the same side is no reason to stop, and can be our own again
        self.wish.finish()
        self.stop(f"the car parks {(*self.bus.states, self.bus.stock_signal)}", now)
      elif side != self.sending:
        wanted = self.pushed
        self.stop(reason, now)
        self.pushed = wanted
      else:
        self.source = source
    elif side is not None and not pressed and self.bus.ready(now) and self.bus.stalk == "" and not any(self.lamps) and self.mask.side is None:
      self.sending, self.source, self.started, self.flashes, self.errors = side, source, now, self.bus.flashes[side], errors
      self.mask.ours(side, now)
      self.log(f"nav signal {side} on" + (" by phone" if source == "phone" else ""))
    return FRAMES[self.sending] if self.sending is not None else []

  def showing(self) -> str:
    """The side that we signal for the route, once the lamp was seen: 'left', 'right' or ''"""
    lit = self.sending is not None and self.source == "nav" and self.bus.flashes[self.sending] > self.flashes
    return self.sending if lit else ""

  def message(self):
    # a data field has no service to init, unlike the other messages
    return messaging.new_message(None, valid=True, customReservedRawData1=self.showing().encode())

  def automatic(self, now) -> list:
    """[what the signal for the route waits for, side, m until it comes on], for the page"""
    if not self.enabled:
      return ["off"]
    if self.given_up:
      return ["failed"]
    if not self.drive:
      return ["op"]
    if not self.bus.alive(now) or self.bus.stalk is None:
      return ["bus"]
    if self.turn is None or self.turn[3] < SLOW:
      return ["route"]
    distance, kind, modifier = self.turn[:3]
    side = SIDES.get(modifier) if kind in TURN_KINDS else None
    if side is None or distance < PASSED:
      return ["none"]
    return ["done"] if self.wish.done else ["wait", side, max(round(distance - DISTANCE), 0)]

  def driver_side(self) -> str:
    """What the driver has on. Ours can still be lit for a moment after we stopped"""
    left, right = self.lamps
    if left and right:
      return "both"
    if self.sending is not None or (self.mask.side is not None and self.mask.driver is None):
      return ""
    return "left" if left else "right" if right else ""

  @contained(lambda: None)
  def state(self, now):
    """For the page: who signals which side, or why nobody does. lamps: what is lit, no matter by whom. The rlog keeps it too"""
    data = {"on": self.sending or "", "by": self.source or "", "driver": self.driver_side(), "auto": self.automatic(now),
            "lamps": [int(x) for x in self.lamps], "lit": int(self.sending is not None and self.bus.flashes[self.sending] > self.flashes)}
    return messaging.new_message(None, valid=True, customReservedRawData2=json.dumps(data).encode())


class Settings:
  """The params, read and written outside of the control loop"""
  def __init__(self, signal, params):
    self.signal, self.params, self.next = signal, params, 0.0

  def read_phone(self):
    try:
      data = self.params.get(PHONE_PARAM)
      if data:
        self.signal.phone = (data["side"] if data["side"] in SIGNAL else "", data["id"], float(data["time"]))
    except Exception:  # nothing that the page could write may end the thread of card
      self.signal.phone = None

  def update(self):
    if not self.signal.supported:
      return
    self.read_phone()
    if time.monotonic() < self.next:
      return
    self.next = time.monotonic() + 0.5
    self.signal.enabled = self.params.get_bool(PARAM)
    side = {1: "left", 2: "right"}.get(self.params.get(TEST_PARAM) or 0)
    if side is not None:
      self.params.remove(TEST_PARAM)
      self.signal.test = side
    if self.signal.status is not None:
      status, self.signal.status = self.signal.status, None
      self.params.put(STATUS_PARAM, status)
