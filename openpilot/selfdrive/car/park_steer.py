"""The steering wheel of the EV6 by the messages of its parking computer: the driver does the pedals and the gear, this turns the wheel. So far as
tests, asked for by tools/ev6/steer_test.py:
  small  20 degrees to both sides, while the car stands
  full   to both ends, while the car stands
  roll   200 degrees to the left and hold, while the driver rolls 4 m at walking pace, then back to straight

And for a parking that the phone page leads (system/mapweb/park_guide.py):
  park   the angle that parkSearch says, as long as it says one and the gear is in D or R

The parking computer sends 0x165 all the time. Ours goes out right behind each of its frames (panda/board/drivers/hyundai_spas.h, which also has the
hard limits). Its own parking does the same dance: state 4, 60 ms later the steering answers with 2 in 0x0EA, state 5 with the angle, and state 3 ends it.
On 2027-01-01 the steering followed this in D, 18 of 20 degrees at 20 a second. In P it let go after 0.24 s. In D it also lets go now and then, after 4 s
once with none of our frames missing: the parking computer goes on saying standby in between. It agrees again when asked, so we ask again.

The same day it let go six times within 5 s and knocked each time. Frame by frame: whenever it agreed with the wheel turned far (22 times, 120 to 400
degrees) its motor kicked towards straight for 10 to 20 ms, as if it began at 0, the wheel jumped by 10 to 45 degrees, a torque of 2000 was felt, and for
that the panda stopped our frames. Near straight (11, 10, 7 degrees) there was none of this. So it only ever takes hold of a wheel that is near straight. When
it lets go of a turned one that is the end, and the driver brings the wheel back. Why it lets go at all is open: none of our frames was missing.

Later that day it held for 38 and 39 s, and in between there were times of 20 s and more where it let go 12 times in 3 s, with the same frames from us. So
a parking first holds the wheel where it is, near straight, until that has gone well for a moment, and the phone page lets the driver wait with the brake.
"""
import json
import math
import os
import time
from collections import deque

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from openpilot.selfdrive.car.nav_signal import BUS, SPAS1, STANDBY, supported

ASK_FILE, RESULT_FILE, STATE_FILE = "/dev/shm/ev6_steer_test", "/dev/shm/ev6_steer_result", "/dev/shm/ev6_steer_state"
WHEEL, STEERING = 0x125, 0xEA
ASK, STEER = 4, 5
GRABBED = "方向盤有人在抓"
ASK_TIME, MIN_ASK = 0.6, 0.06  # s
GRAB = 15.0  # deg: farther from straight the steering kicks when it takes hold of the wheel
HANDS, HANDS_TIME = 350, 0.2  # of the torque at the wheel, s. In two parkings of the car's own it was above for 0.3 s at most, with hands at the wheel
LEAD = 25.0  # deg that the angle we ask for may be ahead of the wheel. It follows about 0.1 s late, and the panda stops it at 40
RAMP = 250.0  # deg/s^2
EASE, HARD, SLOWEST = 250, 450, 0.25  # torque at the wheel: from the first on it goes slower, at the second only this share is left
NEAR, STUCK, STUCK_TIME = 8.0, 2.0, 1.2  # deg, deg, s: farther behind than the first, the wheel has to get on by the second in this time
PAUSE, REST, AGAIN, AGAIN_TIME = 0.2, 10.0, 12, 8.0  # s without a frame and deg/s of the wheel before asking again. How often it may let go in how many s
PANDA_OFF, PANDA_TORQUE = 38.0, 580  # close to what the panda stops (hyundai_spas.h), to say why
TRACE, TRACE_STEP, PULSES = 20, 0.02, 8  # what went before the first time that it let go, for the log: how many, s. And how many peaks of the torque
STEADY, WAIT = 1.5, 20.0  # s that it has to hold on before it turns the wheel in a parking, and how long it tries
FRESH = 0.1
MAX_SPEED = 5.0 / 3.6
ROLL, ROLL_TIME = 4.0, 60.0  # m, s

# mode: (deg/s, [(deg, s to stay there)], degrees are from the start)
MODES = {"small": (20.0, [(20.0, 0.5), (-20.0, 0.5), (0.0, 0.3)], True),
         "full": (120.0, [(420.0, 0.8), (-420.0, 0.8), (0.0, 0.5)], False),
         "roll": (90.0, [(200.0, math.inf), (0.0, 0.5)], False)}
PARK_RATE, PARK_FRESH, PARK_ASK_TIME, MAX_ANGLE = 90.0, 0.7, 2.0, 430.0


def frame(state, angle) -> CanData:
  """Only state and angle: the panda takes the rest from the parking computer's own frame"""
  data = bytearray(24)
  data[11] = state << 2
  data[12:14] = round(angle * 10).to_bytes(2, "little", signed=True)
  data[:2] = hkg_can_fd_checksum(SPAS1, None, data).to_bytes(2, "little")
  return CanData(SPAS1, bytes(data), BUS)


class ParkSteer:
  def __init__(self, CP, log=lambda text: None):
    self.supported, self.log = supported(CP), log
    self.asked = None  # a mode, from the thread that reads the file
    self.result = None  # for the same thread
    self.wheel, self.answer, self.fault, self.torque, self.state = (0.0, -math.inf), (0, -math.inf), False, 0, (None, -math.inf)
    self.sent, self.drops = -math.inf, []
    self.trace, self.traced, self.pulse = deque(maxlen=TRACE), -math.inf, None
    self.speed, self.pace, self.got_on, self.worst = 0.0, 0.0, (0.0, 0.0), (0.0, 0)  # deg/s of the wheel, of what we ask for
    self.phase, self.mode, self.since, self.last, self.hands = None, "small", 0.0, 0.0, None
    self.began = None
    self.steady, self.waits, self.told = False, 0.0, None  # whether it holds on, since when it does not, and what the file says
    self.held = 0.0
    self.order, self.refused = (0, None, -math.inf), None  # press on the phone, deg or None, time. And the press that came to an end
    self.wanted, self.step, self.stay, self.start, self.way, self.seen = 0.0, 0, None, 0.0, 0.0, {}

  def observe(self, can_list, now):
    if not self.supported:
      return
    for _, frames in can_list:
      for address, data, src in frames:
        if src == BUS + 128 and address == SPAS1 and len(data) == 24 and data[11] >> 2 & 7 in (ASK, STEER):
          self.sent = now  # what the panda let out
        if src != BUS:
          continue
        if address == WHEEL and len(data) == 16:
          angle, (before, seen) = int.from_bytes(data[3:5], "little", signed=True) / 10, self.wheel
          if 0.0 < now - seen < FRESH:
            self.speed += ((angle - before) / (now - seen) - self.speed) * 0.2
          self.wheel = angle, now
        elif address == STEERING and len(data) == 24:
          self.answer = data[5] >> 1 & 3, now
          self.fault = bool(data[6] & 0x40 or data[18] & 0x20)
          self.torque = (int.from_bytes(data[10:12], "little") & 0x1FFF) - 4095
          self.note(now)
        elif address == SPAS1 and len(data) == 24:
          self.state = data[11] >> 2 & 7, now

  def note(self, now):
    """The torque at the wheel for the log: each time above what the panda allows [ms, peak], and the last 0.4 s before it let go first"""
    if self.phase is None:
      self.pulse = None
      self.trace.clear()
      return
    if abs(self.torque) > PANDA_TORQUE:
      since, peak = self.pulse or (now, 0)
      self.pulse = since, max(peak, self.torque, key=abs)
    elif self.pulse is not None:
      self.add_pulse(now)
    if now - self.traced >= TRACE_STEP - 0.002 and not self.drops:
      self.traced = now
      self.trace.append((round(self.wheel[0]), round(self.wanted), self.torque))

  def add_pulse(self, now):
    if self.pulse is not None and len(self.seen.get("pulses", ())) < PULSES:
      self.seen.setdefault("pulses", []).append((round((now - self.pulse[0]) * 1000), self.pulse[1]))
    self.pulse = None

  def end(self, why, now, loose=False):
    """loose: it goes on once the driver has brought the wheel back to straight"""
    self.add_pulse(now)
    self.result = {"why": why, "loose": loose, "phase": self.phase, "time": round(now - (self.began or self.since), 2)} | self.seen
    self.log(f"steer test: {self.result}")
    if self.mode == "park":
      self.refused = self.order[0]
    self.phase = self.began = None

  def follow(self, session, angle, now):
    self.order = session, None if angle is None or not math.isfinite(angle) else min(max(angle, -MAX_ANGLE), MAX_ANGLE), now

  def pedals(self, CS) -> str:
    if self.mode == "park" or self.mode == "roll" and self.phase != "ask":
      return "太快了，要時速 5 以下" if CS.vEgo > MAX_SPEED else ""
    return ("" if CS.standstill and CS.vEgo < 0.05 else "車子在動") or ("" if CS.brakePressed else "沒有踩煞車") or ("踩到油門" if CS.gasPressed else "")

  def trouble(self, CS, CC, signalling, now) -> str:
    gear = structs.CarState.GearShifter
    gears = (gear.drive, gear.reverse, gear.neutral) if self.mode == "park" else (gear.drive, gear.reverse)
    self.hands = None if abs(self.torque) < HANDS else self.hands if self.hands is not None else now
    return ("" if CS.canValid else "CAN 訊號不正常") or self.pedals(CS) or \
           ("OP 還開著" if CC.enabled or CC.latActive else "") or ("" if CS.gearShifter in gears else "只能在 D 或 R，P 檔方向機不給轉") or \
           ("方向燈開著" if signalling or self.mode != "park" and (CS.leftBlinker or CS.rightBlinker) else "") or \
           ("" if now - min(self.wheel[1], self.answer[1], self.state[1]) < FRESH else "收不到方向盤或停車電腦的訊號") or \
           ("" if self.state[0] == STANDBY else "原廠自動停車在用") or ("方向機報故障" if self.fault else "") or \
           (GRABBED if self.hands is not None and now - self.hands > HANDS_TIME else "")

  def update(self, CS, CC, signalling, now) -> list[CanData]:
    if not self.supported:
      return []
    asked, self.asked = self.asked, None
    session, order, stamp = self.order
    gear = structs.CarState.GearShifter  # N is on the way from D to R: what holds the wheel goes on, or it would have to take hold of a turned one
    parks = order is not None and now - stamp < PARK_FRESH and (CS.gearShifter in (gear.drive, gear.reverse) or
                                                                self.phase is not None and CS.gearShifter == gear.neutral)
    if self.phase is not None and self.mode == "park" and not parks:
      self.phase = self.began = None  # it does not want the wheel now, or the driver shifts
    if self.phase is None and parks and session != self.refused:
      asked = "park"
    if self.phase is None and asked is None:
      return []
    dt, self.last = min(max(now - self.last, 0.0), 0.02), now
    angle = self.wheel[0]
    if self.phase is None:
      self.phase, self.mode, self.since, self.start, self.way, self.hands = "ask", asked, now, angle, 0.0, None
      self.seen = {"mode": asked, "start": angle, "most_left": angle, "most_right": angle, "way": 0.0, "fastest": 0.0, "off": 0.0, "torque": 0, "drops": 0}
      self.drops = []
      self.steady, self.waits = asked != "park", now
    why = self.trouble(CS, CC, signalling, now)
    self.way += CS.vEgo * dt
    self.seen |= {"most_left": max(self.seen["most_left"], angle), "most_right": min(self.seen["most_right"], angle), "fault": self.fault,
                  "way": round(self.way, 1), "fastest": max(self.seen["fastest"], round(CS.vEgo * 3.6, 1))}
    if why:
      self.end(why, now, why == GRABBED)
      return []
    if not self.steady and now - self.waits > WAIT:
      self.end("方向機現在不肯握住", now, True)
      return []
    if self.phase != "steer" and abs(angle) > GRAB:
      self.end("方向盤先回正", now, True)
      return []
    if self.phase == "pause":
      if now - self.since < PAUSE or abs(self.speed) > REST:  # it springs back when it is let go. Taken hold of while it moves it knocks
        return []
      self.phase, self.since = "again", now
    if self.phase == "ask" and self.mode == "park" and abs(self.speed) > REST:  # the driver is still turning it
      self.since = now
      return []
    if self.phase in ("ask", "again"):
      if self.answer[0] == 2 and now - self.since >= MIN_ASK:
        if self.phase == "ask":
          self.step, self.stay, self.seen["answered"], self.began = 0, None, True, now
        self.phase, self.since, self.wanted, self.pace, self.got_on, self.worst = "steer", now, angle, 0.0, (angle, now), (0.0, 0)
        self.held = angle
      elif now - self.since > (PARK_ASK_TIME if self.mode == "park" else ASK_TIME):
        if not self.steady:
          self.phase, self.since = "pause", now
        else:
          self.end("方向機沒有答應", now)
        return []
      else:
        return [frame(ASK, angle)]
    if self.answer[0] != 2:
      if not self.seen["drops"]:
        self.seen["before"] = list(self.trace)
      self.drops = [t for t in self.drops if now - t < AGAIN_TIME] + [now]
      self.seen["drops"] += 1
      if self.mode == "park" and self.steady:
        self.steady, self.waits = False, now
      if self.steady and len(self.drops) >= AGAIN or abs(angle) > GRAB:
        self.end(self.why_dropped(now), now, True)
      else:
        self.phase, self.since = "pause", now
      return []
    return self.turn(angle, dt, now)

  def why_dropped(self, now) -> str:
    off, torque = self.worst
    return "方向盤跟不上" if off > PANDA_OFF else "方向盤力道太大" if torque > PANDA_TORQUE else "方向機放掉了" if now - self.sent < 0.05 else "C4 底層擋住了"

  def turn(self, angle, dt, now):
    rate, steps, relative = MODES[self.mode] if self.mode != "park" else (PARK_RATE, [(self.order[1], math.inf)], False)
    target, stay = steps[self.step]
    if not self.steady:
      self.steady = now - self.since >= STEADY
      target = self.held
    target += self.start if relative else 0.0
    # not faster than it can stop at the target, and slower while the steering works hard or somebody holds the wheel a little
    left = target - self.wanted
    most = min(rate * min(max((HARD - abs(self.torque)) / (HARD - EASE), SLOWEST), 1.0), math.sqrt(2 * RAMP * abs(left)))
    self.pace += min(max(math.copysign(most, left) - self.pace, -2 * RAMP * dt), RAMP * dt) if left > 0 else \
                 min(max(math.copysign(most, left) - self.pace, -RAMP * dt), 2 * RAMP * dt)
    step = self.pace * dt
    self.wanted = target if abs(left) <= max(abs(step), 0.05) else min(max(self.wanted + step, angle - LEAD), angle + LEAD)
    off = abs(self.wanted - angle)
    self.worst = max(self.worst[0], off), max(self.worst[1], abs(self.torque))
    self.seen |= {"off": max(self.seen["off"], round(off, 1)), "torque": max(self.seen["torque"], abs(self.torque))}
    if off < NEAR or abs(angle - self.got_on[0]) > STUCK:
      self.got_on = angle, now
    if now - self.got_on[1] > STUCK_TIME:
      self.end("方向盤太重轉不動，讓車子慢慢滾一點再試", now)
      return []
    if self.wanted == target and self.mode != "park":
      self.stay = self.stay if self.stay is not None else now
      if now - self.stay >= stay or stay == math.inf and (self.way >= ROLL or now - self.stay > ROLL_TIME):
        self.step, self.stay = self.step + 1, None
        if self.step == len(steps):
          self.end("完成" if self.mode != "roll" or self.way >= ROLL else "時間到，車子沒有走", now)
          return []
    return [frame(STEER, self.wanted)]

  def files(self):
    """Outside of the control loop"""
    if not self.supported:
      return
    try:
      if os.path.exists(ASK_FILE):
        age = time.time() - os.path.getmtime(ASK_FILE)
        with open(ASK_FILE) as f:
          mode = f.read(20).strip()
        os.remove(ASK_FILE)
        self.asked = mode if 0 <= age < 3.0 and mode in MODES else None
      state = self.order[0], self.phase is not None and self.steady
      if self.mode == "park" and state != self.told:
        self.told = state
        with open(STATE_FILE + ".new", "w") as f:
          json.dump({"session": state[0], "steady": state[1]}, f)
        os.replace(STATE_FILE + ".new", STATE_FILE)
      if self.result is not None:
        result, self.result = self.result, None
        with open(RESULT_FILE + ".new", "w") as f:
          json.dump(result, f, ensure_ascii=False)
        os.replace(RESULT_FILE + ".new", RESULT_FILE)
    except OSError:
      pass
