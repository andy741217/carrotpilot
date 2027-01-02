"""EV6: a car, motorcycle or bicycle that comes across in front of us at a junction or out of an alley. It warns, and brakes where openpilot drives.

The one list of all vehicles (allAround) says where each is, how fast it is over the ground and which way it goes. From that: when will it be where we are
going, and will we be there then? Only then it says something. What passes before us or far ahead of us does not count, nor what stands.

While three drives stood at junctions (2027-01-01) the radars had the crossing traffic from 12 to 28 m to the side on, mostly for its whole way, within
1.4 m/s of its real speed. At 45 km/h that is less than two seconds, so it can only soften what comes fast, and it does not see through walls.

It stops us before the other one's way, or not at all: where that is no longer possible it only warns, as stopping in the way would be worse. It can only
lower the acceleration, and the accelerator of the driver always wins. The car's own emergency braking stays as it is.
"""
import math

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.all_around import CAMERA, CORNER, FRONT
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import STEER_TO_CURVE

PARAM = "Ev6CrossTraffic"
OFF, WARN, BRAKE = 0, 1, 2
EventName = custom.OnroadEventSP.EventName
DT = 0.05
MAX_SPEED = 40 / 3.6     # m/s
SLOWEST = 2.0            # m/s, a bicycle
SLOWED, KNOWN = 1.0, 2.0  # m/s for one that came across within the last seconds: it may only make room and go on, as on 2027-01-02, 18:22
ACROSS = 0.7             # sine of the angle between its way and ours: from 45 degrees on
FARTHEST, ASIDE = 30.0, 40.0  # m ahead and to the side
TRUSTED, HALF_TRUSTED = 6, 3  # of 10, how sure the corner radars are of it, and when another sensor sees it too
QUICK = 5.0              # m/s across, for the second one
UNSEEN = 0.3             # s that it may have gone on without being seen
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
TURNED_FROM = 12.0       # m to its way: from there on our bend counts for which way it goes. Nearer, we are there before we have turned
HOLD = 0.4               # s that it goes on after the last sign


def believed(k) -> bool:
  """The corner radars also report echoes that cross the road through a house, and make scooters that wait at the corner move. Of those they are not sure
  themselves: 1 to 4 of 10 in the false warnings that the films of 2027-01-01 and -02 show. Most of those that crossed for real had 6 after 0.1 s"""
  return k.trust >= TRUSTED or (k.trust >= HALF_TRUSTED and abs(k.left) > QUICK and bool(k.sources & (FRONT | CAMERA)))


class Mover:
  __slots__ = ("ahead", "firm", "left", "length", "trust", "x", "y")

  def __init__(self, k):
    self.x, self.y, self.ahead, self.left = k.x, k.y, k.ahead, k.left
    self.length = min(max(k.length, ITS_LENGTH[0]), ITS_LENGTH[1])
    self.trust = k.trust
    self.firm = k.trust >= TRUSTED  # the brakes are only for these: 2027-01-02, 36 km/h, green light, 2.4 m/s^2 for an echo of 3 of 10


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


def oncoming(m, way, curve):
  """Once we have gone along our bend to its way, it does not cross ours but comes toward us, in the other lanes of the road that we turn into.
  2027-01-02, left turn on a green arrow, 22 km/h: 1.5 m/s^2 for a car that came up to the red light there"""
  if way < TURNED_FROM:
    return False
  turned = max(-math.pi / 2, min(curve * (way + 3.75), math.pi / 2))
  return abs(m.left * math.cos(turned) - m.ahead * math.sin(turned)) < ACROSS * math.hypot(m.ahead, m.left)


def danger(m, v, curve):
  """(side, m/s^2 that stop us in time, whether it counts for the brakes) when we would meet"""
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
  return ("left" if m.left < 0.0 else "right"), need, m.firm and not oncoming(m, way, curve)


class CrossTraffic:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.long = CP.openpilotLongitudinalControl
    self.params, self.mode, self.read = Params(), OFF, -math.inf
    self.around = Around()
    self.reset()

  def reset(self):
    self.seen, self.came = {}, {}  # number: when
    self.why = ""  # whom we brake for
    self.accel, self.stop, self.side = None, False, None
    self.until = self.firm = -math.inf  # until when we warn, and until when it also counts for the brakes
    self.ease = None  # m/s^2 while we only stop getting faster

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
        if self.around.sock is not None:
          self.around.forget()
          self.reset()
        return None
      self.receive()
      return self.decide(CS, events, driving, a_prev, now)
    except Exception:
      cloudlog.exception("cross traffic failed, off for this drive")
      self.supported = False
      return None

  def receive(self):
    self.around.receive()

  def movers(self, now):
    """What goes across our way, and has been seen just now"""
    out = []
    for k in self.around.vehicles if self.around.alive(now) else ():
      speed = math.hypot(k.ahead, k.left)
      if k.sources & CORNER:  # the only ones that measure which way it goes
        self.seen[k.number] = now
      slowest = SLOWED if k.number in self.came else SLOWEST
      if k.sure and believed(k) and now - self.seen.get(k.number, -math.inf) < UNSEEN and speed > slowest and abs(k.left) > ACROSS * speed and \
         -LENGTH < k.x < FARTHEST + 5.0 and abs(k.y) < ASIDE:
        if speed > SLOWEST:
          self.came[k.number] = now
        out.append(Mover(k))
    self.seen = {number: t for number, t in self.seen.items() if now - t < UNSEEN}
    self.came = {number: t for number, t in self.came.items() if now - t < KNOWN}
    return out

  def decide(self, CS, events, driving, a_prev, now):
    v, curve = CS.vEgo, CS.steeringAngleDeg * STEER_TO_CURVE
    worst = firm = who = None
    for m in self.movers(now):
      found = danger(m, v, curve)
      if found is None:
        continue
      if worst is None or found[1] > worst[1]:
        worst = found[0], found[1], m
      if found[2] and (firm is None or found[1] > firm):
        firm, who = found[1], m
    if firm is not None:
      self.firm = now + HOLD
      self.why = f"{who.x:.0f} m ahead, {who.y:.0f} m left, {math.hypot(who.ahead, who.left) * 3.6:.0f} km/h, trust {who.trust}"
    if worst is not None:
      if self.side is None:
        m = worst[2]
        cloudlog.warning(f"cross traffic: from the {worst[0]}, {m.x:.0f} m ahead, {m.y:.0f} m left, {math.hypot(m.ahead, m.left) * 3.6:.0f} km/h, " +
                         f"we {v * 3.6:.0f} km/h, needs {worst[1]:.1f} m/s^2")
      self.side, self.until = worst[0], now + HOLD
    elif now > self.until:
      self.side = None
    if now > self.firm:
      self.why = ""
    if self.side is None:
      self.accel, self.stop, self.ease = None, False, None
      return None

    # who stands with the foot on the brake, or waits with openpilot, has seen the traffic
    if v >= ROLLING or CS.gasPressed:
      events.add(EventName.crossTrafficLeft if self.side == "left" else EventName.crossTrafficRight)
    if self.mode != BRAKE or not self.long or not driving or CS.gasPressed or now > self.firm:
      self.accel, self.stop, self.ease = None, False, None
      return None
    need = firm
    if v < ROLLING:
      self.stop = True
    elif need is not None:
      if need > (MOST if self.accel is None else GIVE_UP):
        self.accel = None  # too late to stop before it
      elif need >= BEGIN or self.accel is not None:
        start = min(a_prev, 0.0) if self.accel is None else self.accel
        want = -min(max(need * 1.1, 0.5), MOST)
        self.accel = max(want, start - JERK * DT) if want < start else min(want, start + JERK * DT)
    if self.accel is None and not self.stop:  # no need to brake yet, or too late: but no faster toward it
      self.ease = max((max(a_prev, 0.0) if self.ease is None else self.ease) - JERK * DT, 0.0)
      return self.ease, False
    self.ease = None
    return min(self.accel if self.accel is not None else 0.0, -0.5 if self.stop else 0.0), self.stop
