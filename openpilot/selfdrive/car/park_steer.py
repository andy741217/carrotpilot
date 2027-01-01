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
"""
import json
import math
import os
import time

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from openpilot.selfdrive.car.nav_signal import BUS, SPAS1, STANDBY, supported

ASK_FILE, RESULT_FILE = "/dev/shm/ev6_steer_test", "/dev/shm/ev6_steer_result"
WHEEL, STEERING = 0x125, 0xEA
ASK, STEER = 4, 5
ASK_TIME, MIN_ASK = 0.6, 0.06  # s
MAX_START = 300.0  # deg
HANDS, HANDS_TIME = 350, 0.2  # of the torque at the wheel, s. In two parkings of the car's own it was above for 0.3 s at most, with hands at the wheel
LAG, LAG_TIME = 0.25, 0.3  # s: the wheel follows about 0.1 s late
PAUSE, AGAIN, AGAIN_TIME = 0.1, 6, 5.0  # s without a frame before asking again, and how often in how many s until it is given up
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
    self.phase, self.mode, self.since, self.last, self.hands, self.behind = None, "small", 0.0, 0.0, None, None
    self.began = None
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
          self.wheel = int.from_bytes(data[3:5], "little", signed=True) / 10, now
        elif address == STEERING and len(data) == 24:
          self.answer = data[5] >> 1 & 3, now
          self.fault = bool(data[6] & 0x40 or data[18] & 0x20)
          self.torque = (int.from_bytes(data[10:12], "little") & 0x1FFF) - 4095
        elif address == SPAS1 and len(data) == 24:
          self.state = data[11] >> 2 & 7, now

  def end(self, why, now):
    self.result = {"why": why, "phase": self.phase, "time": round(now - (self.began or self.since), 2)} | self.seen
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
    self.hands = None if abs(self.torque) < HANDS else self.hands if self.hands is not None else now
    return ("" if CS.canValid else "CAN 訊號不正常") or self.pedals(CS) or \
           ("OP 還開著" if CC.enabled or CC.latActive else "") or ("" if CS.gearShifter in (gear.drive, gear.reverse) else "只能在 D 或 R，P 檔方向機不給轉") or \
           ("方向燈開著" if signalling or self.mode != "park" and (CS.leftBlinker or CS.rightBlinker) else "") or \
           ("" if now - min(self.wheel[1], self.answer[1], self.state[1]) < FRESH else "收不到方向盤或停車電腦的訊號") or \
           ("" if self.state[0] == STANDBY else "原廠自動停車在用") or ("方向機報故障" if self.fault else "") or \
           ("方向盤有人在抓" if self.hands is not None and now - self.hands > HANDS_TIME else "")

  def update(self, CS, CC, signalling, now) -> list[CanData]:
    if not self.supported:
      return []
    asked, self.asked = self.asked, None
    session, order, stamp = self.order
    parks = order is not None and now - stamp < PARK_FRESH and CS.gearShifter in (structs.CarState.GearShifter.drive, structs.CarState.GearShifter.reverse)
    if self.phase is not None and self.mode == "park" and not parks:
      self.phase = self.began = None  # it does not want the wheel now, or the driver shifts
    if self.phase is None and parks and session != self.refused:
      asked = "park"
    if self.phase is None and asked is None:
      return []
    dt, self.last = min(max(now - self.last, 0.0), 0.02), now
    angle = self.wheel[0]
    if self.phase is None:
      self.phase, self.mode, self.since, self.start, self.way, self.behind, self.hands = "ask", asked, now, angle, 0.0, None, None
      self.seen = {"mode": asked, "start": angle, "most_left": angle, "most_right": angle, "way": 0.0, "fastest": 0.0, "off": 0.0, "drops": 0}
      self.drops = []
    why = self.trouble(CS, CC, signalling, now) or ("" if self.phase != "ask" or self.mode == "park" or abs(angle) < MAX_START else "方向盤先回正一點")
    self.way += CS.vEgo * dt
    self.seen |= {"most_left": max(self.seen["most_left"], angle), "most_right": min(self.seen["most_right"], angle), "fault": self.fault,
                  "way": round(self.way, 1), "fastest": max(self.seen["fastest"], round(CS.vEgo * 3.6, 1))}
    if why:
      self.end(why, now)
      return []
    if self.phase == "pause":
      if now - self.since < PAUSE:
        return []
      self.phase, self.since = "again", now
    if self.phase in ("ask", "again"):
      if self.answer[0] == 2 and now - self.since >= MIN_ASK:
        if self.phase == "ask":
          self.step, self.stay, self.seen["answered"], self.began = 0, None, True, now
        self.phase, self.since, self.wanted, self.behind = "steer", now, angle, None
      elif now - self.since > (PARK_ASK_TIME if self.mode == "park" else ASK_TIME):
        self.end("方向機沒有答應", now)
        return []
      else:
        return [frame(ASK, angle)]
    if self.answer[0] != 2:
      self.drops = [t for t in self.drops if now - t < AGAIN_TIME] + [now]
      self.seen["drops"] += 1
      if len(self.drops) >= AGAIN:
        self.end("方向機一直放掉" if now - self.sent < 0.05 else "C4 底層擋住了", now)
      else:
        self.phase, self.since = "pause", now
      return []
    return self.turn(angle, dt, now)

  def turn(self, angle, dt, now):
    rate, steps, relative = MODES[self.mode] if self.mode != "park" else (PARK_RATE, [(self.order[1], math.inf)], False)
    target, stay = steps[self.step]
    target += self.start if relative else 0.0
    self.wanted += min(max(target - self.wanted, -rate * dt), rate * dt)
    off = abs(self.wanted - angle)
    self.seen["off"] = max(self.seen["off"], round(off, 1))
    self.behind = None if off < 8.0 + rate * LAG else self.behind if self.behind is not None else now
    if self.behind is not None and now - self.behind > LAG_TIME:
      self.end("方向盤沒有跟著轉", now)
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
      if self.result is not None:
        result, self.result = self.result, None
        with open(RESULT_FILE + ".new", "w") as f:
          json.dump(result, f, ensure_ascii=False)
        os.replace(RESULT_FILE + ".new", RESULT_FILE)
    except OSError:
      pass
