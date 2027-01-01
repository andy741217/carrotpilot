"""A test: does the steering of the EV6 take an angle that is not from the parking computer? While the car stands with the brake pressed the wheel turns
20 degrees to one side, 20 to the other, and back. tools/ev6/steer_test.py asks for it and shows the result.

The parking computer sends 0x165 all the time. Ours goes out right behind each of its frames (panda/board/drivers/hyundai_spas.h, which also has the
hard limits). Its own parking does the same dance: state 4, 60 ms later the steering answers with 2 in 0x0EA, state 5 with the angle, and state 3 ends it.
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
TURN, RATE = 20.0, 20.0  # deg, deg/s
ASK_TIME, MIN_ASK = 0.6, 0.06  # s
MAX_START = 300.0  # deg
HANDS, HANDS_TIME = 300, 0.1  # of the torque at the wheel, s. It was below 200 in most of the car's own, much faster turning
MAX_OFF = 8.0  # deg, the wheel does not follow
FRESH = 0.1


def frame(state, angle) -> CanData:
  """Only state and angle: the panda takes the rest from the parking computer's own frame"""
  data = bytearray(24)
  data[11] = state << 2
  data[12:14] = round(angle * 10).to_bytes(2, "little", signed=True)
  data[:2] = hkg_can_fd_checksum(SPAS1, None, data).to_bytes(2, "little")
  return CanData(SPAS1, bytes(data), BUS)


def plan(t) -> float | None:
  """Degrees from the start, None when it is over"""
  for length, a, b in ((TURN / RATE, 0.0, TURN), (0.5, TURN, TURN), (2 * TURN / RATE, TURN, -TURN), (0.5, -TURN, -TURN), (TURN / RATE, -TURN, 0.0),
                       (0.3, 0.0, 0.0)):
    if t < length:
      return a + (b - a) * t / length
    t -= length
  return None


class ParkSteer:
  def __init__(self, CP, log=lambda text: None):
    self.supported, self.log = supported(CP), log
    self.asked = False  # from the thread that reads the file
    self.result = None  # for the same thread
    self.wheel, self.answer, self.fault, self.torque, self.state = (0.0, -math.inf), (0, -math.inf), False, 0, (None, -math.inf)
    self.phase, self.since, self.start, self.hands = None, 0.0, 0.0, None
    self.seen = {}

  def observe(self, can_list, now):
    if not self.supported:
      return
    for _, frames in can_list:
      for address, data, src in frames:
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
    self.result = {"why": why, "phase": self.phase, "time": round(now - self.since, 2)} | self.seen
    self.log(f"steer test: {self.result}")
    self.phase = None

  def trouble(self, CS, CC, signalling, now) -> str:
    gear = structs.CarState.GearShifter
    self.hands = None if abs(self.torque) < HANDS else self.hands if self.hands is not None else now
    return ("" if CS.canValid else "CAN 訊號不正常") or ("" if CS.standstill and CS.vEgo < 0.05 else "車子在動") or \
           ("" if CS.brakePressed else "沒有踩煞車") or ("踩到油門" if CS.gasPressed else "") or \
           ("OP 還開著" if CC.enabled or CC.latActive else "") or ("" if CS.gearShifter in (gear.drive, gear.park) else "只能在 P 或 D") or \
           ("方向燈開著" if signalling or CS.leftBlinker or CS.rightBlinker else "") or \
           ("" if now - min(self.wheel[1], self.answer[1], self.state[1]) < FRESH else "收不到方向盤或停車電腦的訊號") or \
           ("" if self.state[0] == STANDBY else "原廠自動停車在用") or ("方向機報故障" if self.fault else "") or \
           ("方向盤有人在抓" if self.hands is not None and now - self.hands > HANDS_TIME else "")

  def update(self, CS, CC, signalling, now) -> list[CanData]:
    if not self.supported:
      return []
    asked, self.asked = self.asked, False
    if self.phase is None and not asked:
      return []
    why = self.trouble(CS, CC, signalling, now)
    angle = self.wheel[0]
    if self.phase is None:
      self.phase, self.since, self.start, self.seen = "ask", now, angle, {"start": angle, "most_left": angle, "most_right": angle, "answer": self.answer[0]}
      why = why or ("" if abs(angle) < MAX_START else "方向盤先回正一點")
    self.seen |= {"most_left": max(self.seen["most_left"], angle), "most_right": min(self.seen["most_right"], angle),
                  "answer": max(self.seen["answer"], self.answer[0]), "fault": self.fault}
    if why:
      self.end(why, now)
      return []
    t = now - self.since
    if self.phase == "ask":
      if self.answer[0] == 2 and t >= MIN_ASK:
        self.phase, self.since, self.start, t = "steer", now, angle, 0.0
        self.seen["answered"] = True
      elif t > ASK_TIME:
        self.end("方向機沒有答應", now)
        return []
      else:
        return [frame(ASK, self.start)]
    turn = plan(t)
    if turn is None:
      self.end("完成", now)
      return []
    if self.answer[0] != 2:
      self.end("方向機中途放掉", now)
      return []
    wanted = self.start + turn
    if abs(wanted - angle) > MAX_OFF:
      self.end("方向盤沒有跟著轉", now)
      return []
    return [frame(STEER, wanted)]

  def files(self):
    """Outside of the control loop"""
    if not self.supported:
      return
    try:
      if os.path.exists(ASK_FILE):
        age = time.time() - os.path.getmtime(ASK_FILE)
        os.remove(ASK_FILE)
        self.asked = 0 <= age < 3.0
      if self.result is not None:
        result, self.result = self.result, None
        with open(RESULT_FILE + ".new", "w") as f:
          json.dump(result, f, ensure_ascii=False)
        os.replace(RESULT_FILE + ".new", RESULT_FILE)
    except OSError:
      pass
