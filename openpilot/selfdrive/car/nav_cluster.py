"""The route of the C4 on the instrument cluster of the EV6: the page with the turn arrow. Off by default, an experiment.

These are the messages that the car's own head unit sends for its navigation (0x4CC turn, 0x640 bar, 0x4E8 destination). Their layout is from the
reverse engineering of https://github.com/cheesedasher/ndg (features/can-tx/3D-HIGH-TX.md), where an EV6 showed them. The head unit sends them on the
multimedia CAN. Here they go out on the bus of the ADAS harness: if the cluster also listens there is what the test in P has to show.
Nothing here steers, brakes or signals. Somebody else's message with one of these addresses on a bus of ours: we are quiet for the rest of the drive."""
import functools
import math
import time
from datetime import datetime, timedelta
from zoneinfo import ZoneInfo

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from openpilot.selfdrive.car.nav_signal import supported
from openpilot.selfdrive.navigation.route import INSTRUCTION_AGE

PARAM, TEST_PARAM, STATUS_PARAM = "Ev6NavCluster", "Ev6NavClusterTest", "Ev6NavClusterStatus"
BUS = 0
TURN, BAR, DESTINATION = 0x4CC, 0x640, 0x4E8
ADDRESSES = (TURN, BAR, DESTINATION)
PERIOD = 0.5  # s from one round of the three to the next
CLEARS = 3    # rounds that take the arrow away
NEAR_IN, NEAR_OUT = 400., 450.  # m: from here on the picture of the junction, and back
TIMEZONE = ZoneInfo("Asia/Taipei")
TEST_STEP = 5.  # s for each picture of the test
TEST = (("turn", "right", 100.), ("turn", "left", 200.), ("turn", "straight", 300.), ("turn", "right", 1500.))

# Mapbox's modifier -> code from afar, direction in 7.5 degrees clockwise
ARROWS = {"straight": (0x41, 0x00), "slight right": (0x42, 0x06), "right": (0x43, 0x0C), "sharp right": (0x44, 0x12),
          "sharp left": (0x45, 0x1E), "left": (0x46, 0x24), "slight left": (0x47, 0x2A), "uturn": (0x48, 0x24)}
NEAR, NEAR_UTURN, NEAR_FORK = 0x0D, 0x1F, 0x19
FORKS = {"right": (0xAD, 0x0C), "slight right": (0xAD, 0x0C), "left": (0xAE, 0x24), "slight left": (0xAE, 0x24)}
NO_ARROW = ("arrive", "depart", "roundabout", "rotary", "exit roundabout", "exit rotary")  # never a picture that may be wrong

CLEAR = (CanData(TURN, bytes([0x08, 0, 0, 0, 0, 0, 0, 0]), BUS), CanData(BAR, bytes([0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF, 0xFF, 0]), BUS),
         CanData(DESTINATION, bytes([0, 0, 0, 0, 0, 0, 0x0F, 0]), BUS))


def shown_distance(meters) -> tuple[int, int, bool]:
  """whole, tenths, is it km"""
  if meters < 1000:
    step = 10 if meters < 500 else 50
    rounded = int(round(max(meters, 0.) / step) * step)
    if rounded < 1000:
      return rounded, 0, False
    meters = 1000.
  tenths = min(int(round(meters / 100)), 9999)
  return tenths // 10, tenths % 10, True


def turn_frame(kind, modifier, meters, near) -> CanData | None:
  fork = kind in ("fork", "off ramp") and modifier in FORKS
  arrow = FORKS[modifier] if fork else ARROWS.get(modifier)
  if arrow is None or kind in NO_ARROW:
    return None
  far, direction = arrow
  whole, tenths, km = shown_distance(meters)
  low, high = whole.to_bytes(2, "little")
  if near and not km:
    code = NEAR_FORK if fork else NEAR_UTURN if modifier == "uturn" else NEAR
    data = [code, 0, 0, direction, low, high, 0, 0]
  else:
    data = [far, 0, 0, 0xFF, low, high, 0xF1 if km else 0xF0, tenths << 4]
  return CanData(TURN, bytes(data), BUS)


def bar_frame(meters, near) -> CanData:
  level = int(min(max(meters / NEAR_OUT, 0.), 1.) * 10) * 10 if near else 0
  return CanData(BAR, bytes([0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF, 0xFF, level]), BUS)


def destination_frame(meters, arrival: datetime, direction) -> CanData:
  whole, tenths, km = shown_distance(meters)
  return CanData(DESTINATION, bytes([tenths << 4 | km, arrival.hour, arrival.minute, direction, *whole.to_bytes(2, "little"), 0x60, 0]), BUS)


def frames(kind, modifier, meters, near, left, arrival) -> list[CanData] | None:
  turn = turn_frame(kind, modifier, meters, near)
  if turn is None:
    return None
  return [turn, bar_frame(meters, near), destination_frame(left, arrival, turn.dat[3])]


def contained(default):
  """An error here must never stop card, which steers and brakes"""
  def wrap(function):
    @functools.wraps(function)
    def run(self, *args):
      if self.supported:
        try:
          return function(self, *args)
        except Exception as e:
          self.supported = False
          self.log(f"nav cluster failed: {e!r}")
      return default()
    return run
  return wrap


class NavCluster:
  def __init__(self, CP, log=lambda text: None):
    self.supported, self.log = supported(CP), log
    self.enabled = False   # the driver's switch, from the thread that reads the params
    self.test = False      # a test was asked for
    self.status = None     # for the same thread
    self.others = None     # (address, bus) of somebody else's message
    self.near = False
    self.next, self.clears = 0., 0
    self.test_start = None
    self.waiting: list[CanData] = []   # one frame in each step of card

  @contained(lambda: None)
  def observe(self, can_list):
    if self.others is None:
      for _, messages in can_list:
        for address, _, src in messages:
          if address in ADDRESSES and src < 3:  # from 128 on: what we sent ourselves
            self.others = address, src
            self.status = f"車子自己有送 {address:#x}（bus {src}），已停止"
            self.log(f"nav cluster: {address:#x} is already on bus {src}")
            return

  def route(self, CS, sm, now) -> list[CanData] | None:
    if not (sm.seen["navInstruction"] and sm.alive["navInstruction"] and sm.valid["navInstruction"]):
      return None
    age = now - sm.logMonoTime["navInstruction"] / 1e9
    if not 0. <= age < INSTRUCTION_AGE:
      return None
    nav, driven = sm["navInstruction"], max(CS.vEgo, 0.) * age
    meters = max(nav.maneuverDistance - driven, 0.)
    if not math.isfinite(meters) or not math.isfinite(nav.distanceRemaining) or not math.isfinite(nav.timeRemaining):
      return None
    self.near = meters < (NEAR_OUT if self.near else NEAR_IN)
    arrival = datetime.now(TIMEZONE) + timedelta(seconds=min(max(nav.timeRemaining, 0.), 86400.))
    return frames(nav.maneuverType, nav.maneuverModifier or "straight", meters, self.near, max(nav.distanceRemaining - driven, 0.), arrival)

  def picture(self, CS, sm, now) -> list[CanData] | None:
    """What the cluster is to show, None: nothing"""
    parked = CS.gearShifter == structs.CarState.GearShifter.park and CS.standstill
    if self.test:
      self.test = False
      self.test_start = now if parked else None
      self.status = "測試中：看儀表的右轉箭頭那一頁" if parked else "沒有開始：要在 P 檔"
    if self.test_start is not None:
      step = int((now - self.test_start) / TEST_STEP)
      if parked and step < len(TEST):
        kind, modifier, meters = TEST[step]
        return frames(kind, modifier, meters, meters < NEAR_IN, 8300., datetime.now(TIMEZONE) + timedelta(minutes=15))
      self.test_start = None
      self.status = "測試結束：已送出右轉、左轉、直走、1.5 公里右轉" if parked else "測試中斷：離開 P 檔"
    return self.route(CS, sm, now) if self.enabled else None

  @contained(list)
  def update(self, CS, sm, now) -> list[CanData]:
    """The frames of this 100 Hz step, at most one"""
    if self.others is not None:
      self.waiting = []
      return []
    if now >= self.next:
      self.next = now + PERIOD
      shown = self.picture(CS, sm, now)
      if shown is not None:
        self.clears = CLEARS
        self.waiting = list(shown)
      elif self.clears:
        self.clears -= 1
        self.waiting = list(CLEAR)
    return [self.waiting.pop(0)] if self.waiting else []


class ClusterSettings:
  """The params, read and written outside of the control loop"""
  def __init__(self, cluster, params):
    self.cluster, self.params, self.next = cluster, params, 0.

  def update(self):
    if not self.cluster.supported or time.monotonic() < self.next:
      return
    self.next = time.monotonic() + 0.5
    self.cluster.enabled = self.params.get_bool(PARAM)
    if self.params.get(TEST_PARAM):
      self.params.remove(TEST_PARAM)
      self.cluster.test = True
    if self.cluster.status is not None:
      status, self.cluster.status = self.cluster.status, None
      self.params.put(STATUS_PARAM, status)
