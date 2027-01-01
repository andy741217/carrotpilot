"""EV6: a car, motorcycle or bicycle that comes across in front of us at a junction or out of an alley. It warns, and brakes where openpilot drives.

The corner radars say of everything that moves where it is, how fast it is over the ground and which way it goes. From that: when will it be where we are
going, and will we be there then? Only then it says something. What passes before us or far ahead of us does not count, nor what stands.

While three drives stood at junctions (2027-01-01) the radars had the crossing traffic from 12 to 28 m to the side on, mostly for its whole way, within
1.4 m/s of its real speed. At 45 km/h that is less than two seconds, so it can only soften what comes fast, and it does not see through walls.

It stops us before the other one's way, or not at all: where that is no longer possible it only warns, as stopping in the way would be worse. It can only
lower the acceleration, and the accelerator of the driver always wins. The car's own emergency braking stays as it is.
"""
import math

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.moving import STEER_TO_CURVE

PARAM = "Ev6CrossTraffic"
OFF, WARN, BRAKE = 0, 1, 2
EventName = custom.OnroadEventSP.EventName
DT = 0.05
LISTS = (*range(0x241, 0x250), *range(0x279, 0x288))  # as CORNER_OBJECT_* in the DBC
RAW = [a.to_bytes(4, "little") for a in LISTS]
SIZE = 24
MAX_SPEED = 40 / 3.6     # m/s
SLOWEST = 2.0            # m/s, a bicycle
ACROSS = 0.7             # sine of the angle between its way and ours: from 45 degrees on
FARTHEST, ASIDE = 30.0, 40.0  # m ahead and to the side
FRESH = 0.25             # s without a report
SEEN, MEASURED = 3, 0.3  # reports before it counts, and s since the last one that was no guess
JUMP = 2.5               # m, more is another one with the same number
SAME = 3.0, 3.0          # m and m/s between the two lists for one vehicle
HALF_WIDTH, LENGTH = 0.95, 4.68  # m, ours
ITS_HALF_WIDTH = 1.0     # m
ITS_LENGTH = 1.9, 6.0    # m, what we believe of its length
MARGIN = 0.5             # s before and after it
SOON = 3.0               # s until it is there
ROLLING = 0.5            # m/s, less is standing
START = 1.5              # m/s that we count with when we stand, and m ahead of us that we would be in it at once
START_ROOM = 6.0
KEEP = 0.5               # m that we stay away from its way
DELAY = 0.3              # s until the brakes act
BEGIN, MOST = 1.0, 3.5   # m/s^2 that it takes to stop in time: from there on we brake, and the most that openpilot may
GIVE_UP = 7.0            # m/s^2, the same once we brake: the numbers wander, and half a metre into its way is still better than going on
JERK = 8.0               # m/s^3
HOLD = 0.4               # s that it goes on after the last sign


def bits(raw, start, size, signed=False):
  value = raw >> start & ((1 << size) - 1)
  return value - (1 << size) if signed and value >> (size - 1) else value


class Mover:
  __slots__ = ("t", "sure", "x", "y", "ahead", "left", "length", "count")

  def __init__(self, t, x, y, ahead, left, length, guess):
    self.t, self.x, self.y, self.ahead, self.left, self.length = t, x, y, ahead, left, length
    self.sure, self.count = -math.inf if guess else t, 1


def meeting(m, v, curve):
  """For one that moves straight on, and we along our bend: (s until it is in our way, s until it is out of it, m from our bumper to its way), or None"""
  side = m.y - curve * max(m.x + 3.75, 0.0) ** 2 / 2  # the bend starts at our rear axle
  if side * m.left >= 0.0 and abs(side) > HALF_WIDTH + m.length / 2:
    return None  # goes away
  closing = abs(m.left)
  toward = abs(side) if side * m.left < 0.0 else -abs(side)
  reach = HALF_WIDTH + m.length / 2
  come, gone = (toward - reach) / closing, (toward + reach) / closing
  if gone < 0.0:
    return None
  way = m.x + m.ahead * max((come + gone) / 2, 0.0) - ITS_HALF_WIDTH
  return max(come, 0.0), gone, way


def danger(m, v, curve):
  """(side, m/s^2 that stop us in time) when we would meet"""
  met = meeting(m, v, curve)
  if met is None:
    return None
  come, gone, way = met
  if come > SOON or way > FARTHEST or way < -LENGTH:
    return None
  if v < ROLLING and way > START_ROOM:
    return None
  speed = max(v, START)
  enter, leave = max(way, 0.0) / speed, (way + 2 * ITS_HALF_WIDTH + LENGTH) / speed
  if enter > gone + MARGIN or leave < come - MARGIN:
    return None
  room = way - KEEP - v * DELAY
  need = 0.0 if v < ROLLING and way > 0.0 else v ** 2 / (2 * room) if room > 0.1 else math.inf
  return ("left" if m.left < 0.0 else "right"), need


class CrossTraffic:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.long = CP.openpilotLongitudinalControl
    self.params, self.mode, self.read, self.sock = Params(), OFF, -math.inf, None
    self.reset()

  def reset(self):
    self.movers = {}
    self.accel, self.stop, self.side = None, False, None
    self.until = -math.inf

  def update(self, sm, events, driving, a_prev, now):
    """20 times a second. driving: openpilot has the speed. Returns (the most acceleration, stand still) or None. now: monotonic s. An error here must
    never stop the planner"""
    if not self.supported:
      return None
    try:
      if now - self.read > 3.0:
        self.read, mode = now, self.params.get(PARAM, return_default=True)
        self.mode = mode if mode in (WARN, BRAKE) else OFF
      CS = sm["carState"]
      if self.mode == OFF or CS.vEgo > MAX_SPEED or CS.gearShifter != car.CarState.GearShifter.drive:
        if self.sock is not None:
          self.sock = None
          self.reset()
        return None
      self.receive()
      return self.decide(CS, events, driving, a_prev, now)
    except Exception:
      cloudlog.exception("cross traffic failed, off for this drive")
      self.supported = False
      return None

  def receive(self):
    if self.sock is None:
      self.sock = messaging.sub_sock("can")
    for raw in messaging.drain_sock_raw(self.sock):
      if any(a in raw for a in RAW):
        event = messaging.log_from_bytes(raw)
        for frame in event.can:
          if frame.src in (0, 1) and frame.address in LISTS and len(frame.dat) == SIZE:
            self.frame(event.logMonoTime * 1e-9, frame.address, bytes(frame.dat))

  def frame(self, t, address, data):
    raw = int.from_bytes(data, "little")
    number, x, speed = bits(raw, 24, 6), bits(raw, 64, 12, True) * 0.1, bits(raw, 128, 10) * 0.1
    if not number or not -LENGTH < x < FARTHEST + 5.0 or speed < SLOWEST or bits(raw, 58, 2) != 2:
      return
    heading = math.radians(bits(raw, 138, 9, True))
    y, length, guess = bits(raw, 76, 11, True) * 0.1, bits(raw, 41, 7) * 0.1, bits(raw, 61, 1)
    if abs(math.sin(heading)) < ACROSS or abs(y) > ASIDE:
      return
    ahead, left = speed * math.cos(heading), speed * math.sin(heading)
    key = address >= 0x279, number
    m, length = self.movers.get(key), min(max(length, ITS_LENGTH[0]), ITS_LENGTH[1])
    if m is None or t - m.t > FRESH or math.hypot(x - m.x - m.ahead * (t - m.t), y - m.y - m.left * (t - m.t)) > JUMP or m.left * left < 0.0:
      self.movers[key] = Mover(t, x, y, ahead, left, length, guess)
      return
    m.t, m.x, m.y, m.length, m.count = t, x, y, length, m.count + 1
    m.ahead += 0.4 * (ahead - m.ahead)
    m.left += 0.4 * (left - m.left)
    if not guess:
      m.sure = t

  def decide(self, CS, events, driving, a_prev, now):
    self.movers = {key: m for key, m in self.movers.items() if now - m.t < FRESH}
    v, curve = CS.vEgo, CS.steeringAngleDeg * STEER_TO_CURVE
    worst = None
    for m in self.movers.values():
      if m.count >= SEEN and now - m.sure < MEASURED:
        found = danger(m, v, curve)
        if found is not None and (worst is None or found[1] > worst[1]):
          worst = *found, m
    if worst is not None:
      if self.side is None:
        m = worst[2]
        cloudlog.warning(f"cross traffic: from the {worst[0]}, {m.x:.0f} m ahead, {m.y:.0f} m left, {math.hypot(m.ahead, m.left) * 3.6:.0f} km/h, " +
                         f"we {v * 3.6:.0f} km/h, needs {worst[1]:.1f} m/s^2")
      self.side, self.until = worst[0], now + HOLD
    elif now > self.until:
      self.side = None
    if self.side is None:
      self.accel, self.stop = None, False
      return None

    # who stands with the foot on the brake, or waits with openpilot, has seen the traffic
    if v >= ROLLING or CS.gasPressed:
      events.add(EventName.crossTrafficLeft if self.side == "left" else EventName.crossTrafficRight)
    if self.mode != BRAKE or not self.long or not driving or CS.gasPressed:
      self.accel, self.stop = None, False
      return None
    need = worst[1] if worst is not None else None
    if v < ROLLING:
      self.stop = True
    elif need is not None:
      if need > (MOST if self.accel is None else GIVE_UP):
        self.accel = None  # too late to stop before it
      elif need >= BEGIN or self.accel is not None:
        start = min(a_prev, 0.0) if self.accel is None else self.accel
        want = -min(max(need * 1.1, 0.5), MOST)
        self.accel = max(want, start - JERK * DT) if want < start else min(want, start + JERK * DT)
    if self.accel is None and not self.stop:
      return None
    return min(self.accel if self.accel is not None else 0.0, -0.5 if self.stop else 0.0), self.stop
