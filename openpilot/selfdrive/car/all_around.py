"""EV6: every vehicle around us once, with one number for as long as it is there: ahead, beside and behind. Out of the front radar, both lists of the
corner radars and the objects of the car's own camera.

Everybody reads this one list (allAround, 20 times a second, see all_aroundd.py): overtaking, the guard for lane changes, cut-ins, what comes across, and the
page of the phone. When the process is gone, each of them does what it did without radars. Only the car ahead is still chosen in radard.py from the radars themselves, with the same rule (radar_merge.py): following a car must
not hang on one more process.

What each one is good for (three drives in town, 2027-01-01):
- front radar: place ahead, right to 0.5 m over 74 m of driving. Most of what it reports is the roadside
- corner radars: all around us, and the real speed and way of what comes across, within 1.4 m/s. They hardly report what stands
- camera: what it is, and parked cars. It puts them up to an eighth too near or too far, always by the same share. So it only says where one is when
  no radar does, and then by what the radars had taught us about it

Axes: x ahead of our front bumper, y to the left, to the middle of the vehicle. Speeds over the ground.
"""
import math
from collections import deque

from openpilot.selfdrive.car.moving import turn_rate

FRONT, CORNER, CAMERA = 1, 2, 4
FRONT_RADAR = range(0x210, 0x220)   # two objects each, 32 bytes, 25 times a second
LISTS = (range(0x241, 0x250), range(0x279, 0x288))  # one each, 24 bytes, 20 times a second
OBJECTS = range(0x180, 0x185)       # two each, 32 bytes, 33 times a second. The body's CAN has another 0x180, with 8 bytes
SIZES = dict.fromkeys((*FRONT_RADAR, *OBJECTS), 32) | dict.fromkeys((*LISTS[0], *LISTS[1]), 24)
UNKNOWN, TRUCK, CAR, SCOOTER = 0, 1, 2, 3  # as the camera calls them

AXLE = 3.75              # m from our rear axle, around which we turn, to the front bumper
LATERAL = {FRONT: 0.25, CORNER: 0.3, CAMERA: 0.0}  # m, puts followers at 0 and both neighbouring lanes at the same distance
HALF = 2.1               # m from the end that a radar sees to the middle, until it is known better
MOVING = 2.5             # m/s over the ground that it takes to begin a vehicle
ROADSIDE = 0.2           # of our speed, the same for the roadside: the faster we are, the more a rail or a sign seems to move (2027-01-01: 9 to 11 km/h)
OURS_AHEAD, OURS_SIDE = 20.0, 8.0  # m ahead from where, and to the side up to where, a slow one is never taken for the roadside
FAST = 14.0              # m/s from which on what stands beyond our side and only the camera sees is the roadside, not a parked car
BESIDE = 20.0, 2.0       # m ahead up to where, and to the side from where, the corner radars see everybody: one that they don't is none
FRONT_TURN = 0.05       # rad/s, and the front radar alone begins none
FRONT_SIDE = 3.0, 0.15   # m, and m per m ahead: the same farther to the side
AHEAD, BEHIND, ASIDE = 150.0, -110.0, 60.0
GATE = 3.5, 1.6, 3.5     # m along its way, m across it, m/s between a vehicle and a report of it
CLOSE = 2.5, 1.3, 2.5    # the same within which two vehicles are one
CAMERA_GATE = 4.0, 0.16  # m, or that share of the distance
PLACE, SPEED = 0.45, 0.4  # of the way to what is measured, per report
SHARE = 0.1              # the same for how far off the camera is
RADAR_HOLD = 0.3         # s after the last radar report that the camera does not say where
SURE, DROVE = 3, 5.0     # reports until it counts, and m that one has to drive that only the front radar sees: a rail can look like a car
LOST, LOST_NEAR, LOST_CAMERA = 0.8, 1.2, 0.5  # s without a report. Near us the radars lose one for a moment
TRUSTED = 8              # of 10, how sure the corner radars are of an object themselves. A real one gets there within a second, a reflection of one never does
DOUBTED = 8.0, -5.0      # m: farther to the side than this, from the second one on ahead, they have to be that sure when nobody else sees it. Only when we
#                          drive faster than FAST: at a junction, in our lanes and behind us nothing may come later
ONE = 35.0, 3.0, 1.2, 1.8, 0.055  # m ahead from where on one that only the corner radars see is the one that the front radar sees: m along, m/s, m to the
#                          side, and that more per m. At 60 m the corner radars are 2.5 m off to the side (film of 2027-01-01)
STILL = 100.0, 25.0, 120  # m ahead and to the side, and how many: what stands, for the picture on the phone
LOST_UNSURE = 0.25       # s, the same until it counts: one or two reports are no vehicle that we lost
TREND = 1.0, 0.6         # s of speeds for the acceleration, and the least


def bits(raw, start, size, signed=False):
  value = raw >> start & ((1 << size) - 1)
  return value - (1 << size) if signed and value >> (size - 1) else value


class Vehicle:
  __slots__ = ("number", "x", "y", "ahead", "left", "length", "kinds", "share", "seen", "first", "count", "way", "speeds", "trust", "double", "doubted")

  def __init__(self, number, t, x, y, ahead, left, source):
    self.number, self.x, self.y, self.ahead, self.left = number, x, y, ahead, left
    self.length, self.kinds, self.share = 2 * HALF, {}, None
    self.seen, self.first, self.count, self.way = {source: t}, t, 1, 0.0
    self.speeds = deque(maxlen=30)
    self.trust = 0  # the most that the corner radars have been sure of it
    self.double = self.doubted = False  # not to be believed, see doubts()

  @property
  def last(self):
    return max(self.seen.values())

  @property
  def speed(self):
    return math.hypot(self.ahead, self.left)

  @property
  def kind(self):
    return max(self.kinds, key=self.kinds.get) if self.kinds else UNKNOWN

  def sure(self):
    if self.count < SURE:
      return False
    if self.double or self.doubted:
      return False
    return set(self.seen) != {FRONT} or self.way >= DROVE

  def sources(self, now):
    return sum(source for source, t in self.seen.items() if now - t < RADAR_HOLD)

  def accel(self):
    """m/s^2, of its speed along our way"""
    if len(self.speeds) < 2 or self.speeds[-1][0] - self.speeds[0][0] < TREND[1]:
      return 0.0
    n = len(self.speeds)
    mt, mv = sum(s[0] for s in self.speeds) / n, sum(s[1] for s in self.speeds) / n
    return sum((s[0] - mt) * (s[1] - mv) for s in self.speeds) / max(sum((s[0] - mt) ** 2 for s in self.speeds), 1e-6)


class AllAround:
  def __init__(self):
    self.vehicles, self.next = [], 1
    self.standing = []  # (x, y) of what stands, as it was reported in this cycle
    self.reports = {}  # (address, place) -> (time, source, bytes as a number)
    self.heard = {FRONT: -math.inf, CORNER: -math.inf, CAMERA: -math.inf}
    self.t = None
    self.v, self.turn = 0.0, 0.0

  def frame(self, t, address, data):
    """One CAN frame of the radars or the camera"""
    if len(data) != SIZES.get(address):
      return
    raw = int.from_bytes(data, "little")
    if len(data) == 24:
      self.heard[CORNER] = t
      self.reports[address, 0] = t, CORNER, raw
    else:
      source = FRONT if address in FRONT_RADAR else CAMERA
      self.heard[source] = t
      for place, one in enumerate((raw & (1 << 128) - 1, raw >> 128)):
        self.reports[address, place] = t, source, one

  def alive(self, source, now) -> bool:
    return now - self.heard[source] < 0.3

  def moves(self, x, y, speed) -> bool:
    """Fast enough to begin a vehicle, and not the roadside"""
    ours = x > OURS_AHEAD and abs(y) < OURS_SIDE
    return speed > (MOVING if ours else max(MOVING, ROADSIDE * self.v))

  def unseen(self, x, y) -> bool:
    """It would be beside us or close ahead in the next lane, where the corner radars should see it too"""
    return x < BESIDE[0] and abs(y) > BESIDE[1] and self.heard[CORNER] > self.heard[FRONT] - 0.3

  def read(self, source, raw, age):
    """(x, y, speed ahead, speed to the left or None, length or None, kind, may begin a vehicle), or None. For the camera x is the nearer end as it says it"""
    v, turn = self.v, self.turn
    if source == CORNER:
      x = bits(raw, 64, 12, True) * 0.1
      if not bits(raw, 24, 6) or x > 204.0:
        return None
      speed, heading, y = bits(raw, 128, 10) * 0.1, math.radians(bits(raw, 138, 9, True)), bits(raw, 76, 11, True) * 0.1 + LATERAL[CORNER]
      ahead, left = speed * math.cos(heading), speed * math.sin(heading)
      begin = self.moves(x, y, speed) and bits(raw, 58, 2) == 2 and not bits(raw, 61, 1)
      out = x, y, ahead, left, bits(raw, 41, 7) * 0.1, UNKNOWN, begin
    elif source == FRONT:
      if bits(raw, 52, 3) != 3:  # 4: guessed
        return None
      x, y = bits(raw, 64, 12) * 0.05, bits(raw, 76, 12, True) * 0.05 + LATERAL[FRONT]
      ahead = bits(raw, 88, 14, True) * 0.01 + v - turn * y
      # in a turn, and far to the side, the roadside seems to move too
      begin = self.moves(x, y, abs(ahead)) and abs(turn) < FRONT_TURN and abs(y) < FRONT_SIDE[0] + FRONT_SIDE[1] * x and not self.unseen(x, y)
      out = x, y, ahead, None, None, UNKNOWN, begin
    else:
      kind = bits(raw, 60, 3)
      if not bits(raw, 24, 7) or kind not in (TRUCK, CAR, SCOOTER):
        return None
      x, y = bits(raw, 64, 13) * 0.05, bits(raw, 78, 12) * 0.05 - 102.4
      rel = bits(raw, 91, 12) * 0.05 - 100.0  # what it says of the speed to the side makes parked cars cross the road
      if x < 0.3 or rel < -99.0:
        return None
      ahead = rel + v - turn * y
      # parked cars and scooters are what the radars miss, so these count by the camera alone
      away = self.v > FAST and abs(y) > OURS_SIDE and abs(ahead) < ROADSIDE * self.v
      begin = x < 60.0 and not away and (kind == SCOOTER or abs(ahead) < MOVING or not self.unseen(x, y))
      out = x, y, ahead, None, None, kind, begin
    x, y, ahead, left = out[:4]
    if not BEHIND < x < AHEAD or abs(y) > ASIDE:
      return None
    x += (ahead - v + turn * y) * age
    y += ((left or 0.0) - turn * (x + AXLE)) * age
    return x, y, *out[2:]

  @staticmethod
  def miss(k, x, y, ahead, left, gate):
    """How badly a report fits a vehicle, or None. Along its way a place is less sure than across it"""
    dx, dy, dv = x - k.x, y - k.y, math.hypot(ahead - k.ahead, 0.0 if left is None else left - k.left)
    speed = k.speed
    if speed > MOVING:
      c, s = k.ahead / speed, k.left / speed
      dx, dy = dx * c + dy * s, dy * c - dx * s
    return abs(dx) + 1.5 * abs(dy) + dv if abs(dx) < gate[0] and abs(dy) < gate[1] and dv < gate[2] else None

  def middle(self, k, x):
    """The front radar and the camera give the end that they see"""
    half = (k.length if k is not None else 2 * HALF) / 2
    if k is not None and k.speed > MOVING and abs(k.left) > abs(k.ahead):
      half = 0.9  # its side
    return x + half

  def step(self, now, v, steering_deg):
    """Once all of a cycle has been heard. now: s, v: our speed in m/s. Returns the vehicles"""
    dt = 0.0 if self.t is None else now - self.t
    if not 0.0 <= dt < 0.5:
      self.vehicles, dt = [], 0.0
    self.t, self.v, self.turn = now, v, turn_rate(v, steering_deg)
    for k in self.vehicles:
      k.x, k.y = k.x + (k.ahead - v + self.turn * k.y) * dt, k.y + (k.left - self.turn * (k.x + AXLE)) * dt
      k.ahead, k.left = k.ahead + self.turn * k.left * dt, k.left - self.turn * k.ahead * dt
      k.way += k.speed * dt

    reports, self.reports, self.standing = self.reports, {}, []
    for bank in (LISTS[1], LISTS[0], FRONT_RADAR, OBJECTS):  # the first one that has a vehicle begins it
      self.take(now, [(t, source, raw) for (address, _), (t, source, raw) in reports.items() if address in bank and now - t < 0.2])

    for k in self.vehicles:
      if k.last == now:
        k.speeds.append((now, k.ahead))
      while k.speeds and now - k.speeds[0][0] > TREND[0]:
        k.speeds.popleft()
    self.tidy(now)
    return self.vehicles

  def take(self, now, reports):
    """All reports of one list"""
    seen, trust = [], []
    for t, source, raw in reports:
      one = self.read(source, raw, now - t)
      if one is not None:
        seen.append((source, one))
        trust.append(bits(raw, 31, 5) if source == CORNER else 0)
        x, y, ahead, left = one[:4]
        if source != CAMERA and x < STILL[0] and abs(y) < STILL[1] and len(self.standing) < STILL[2] and \
           math.hypot(ahead, left or 0.0) < max(MOVING, ROADSIDE * self.v):
          self.standing.append((x, y))
    pairs = []
    for i, (source, (x, y, ahead, left, *_)) in enumerate(seen):
      for k in self.vehicles:
        if source == CAMERA:
          at = self.middle(k, x / k.share if k.share is not None else x)
          gate = max(CAMERA_GATE[0], CAMERA_GATE[1] * x) if k.share is None else GATE[0], *GATE[1:]
        else:
          at, gate = x if source == CORNER else self.middle(k, x), GATE
        miss = self.miss(k, at, y, ahead, left, gate)
        if miss is not None:
          pairs.append((miss, i, k, at))
    used, taken = set(), set()
    for _, i, k, at in sorted(pairs, key=lambda q: q[0]):
      if i in used:
        continue
      used.add(i)  # a second report of the same one is no second vehicle
      if k.number not in taken:
        taken.add(k.number)
        self.see(k, now, *seen[i], at)
        k.trust = max(k.trust, trust[i])
    for i, (source, (x, y, ahead, left, length, kind, begin)) in enumerate(seen):
      if i in used or not begin:
        continue
      at = x if source == CORNER else self.middle(None, x)
      if any(self.miss(k, at, y, ahead, left, CLOSE) is not None for k in self.vehicles):
        continue
      k = Vehicle(self.next, now, at, y, ahead, left or 0.0, source)
      self.next = self.next % 0xFFFFFFF + 1
      k.trust = trust[i]
      if length:
        k.length = length
      if kind:
        k.kinds[kind] = 1
      self.vehicles.append(k)

  @staticmethod
  def see(k, now, source, one, at):
    x, y, ahead, left, length, kind, _ = one
    radar = max(k.seen.get(FRONT, -math.inf), k.seen.get(CORNER, -math.inf))
    if source == CAMERA:
      k.kinds[kind] = min(k.kinds.get(kind, 0) + 1, 60)
      for other in k.kinds:
        if other != kind:
          k.kinds[other] = max(k.kinds[other] - 1, 0)
      if now - radar < RADAR_HOLD and k.x > 8.0:
        share = min(max(x / max(k.x - k.length / 2, 1.0), 0.8), 1.25)
        k.share = share if k.share is None else k.share + SHARE * (share - k.share)
    k.count = k.count + 1
    if source == CAMERA and now - radar < RADAR_HOLD:
      k.seen[source] = now
      return  # a radar knows better where
    side = 0.15 if source == FRONT and now - k.seen.get(CORNER, -math.inf) < RADAR_HOLD else PLACE  # the least sure of the place across
    k.x += PLACE * (at - k.x)
    k.y += side * (y - k.y)
    k.ahead += SPEED * (ahead - k.ahead)
    if left is not None:
      k.left += SPEED * (left - k.left)
    if length:
      k.length += 0.2 * (min(max(length, 1.5), 12.0) - k.length)
    k.seen[source] = now

  def doubts(self, now):
    """What only the corner radars see, on a fast road. To the side they also report echoes of one that is somewhere else. Far ahead they put a vehicle up
    to some m beside where it is, so it is there twice. Both stay in the list, as not sure, until somebody else sees them or they are near"""
    for k in self.vehicles:
      k.doubted = self.v > FAST and set(k.seen) == {CORNER} and k.trust < TRUSTED and abs(k.y) > DOUBTED[0] and k.x > DOUBTED[1]
      if self.v < FAST or k.x < ONE[0] or k.sources(now) & (FRONT | CAMERA):
        k.double = False
      elif not k.double and k.sources(now) == CORNER:
        k.double = any(o is not k and o.sources(now) & FRONT and abs(o.x - k.x) < ONE[1] and abs(o.ahead - k.ahead) < ONE[2] and
                       abs(o.y - k.y) < ONE[3] + ONE[4] * (k.x - ONE[0]) for o in self.vehicles)

  def tidy(self, now):
    """Forget who is gone, and make one of two that turned out to be the same"""
    keep = []
    for k in sorted(self.vehicles, key=lambda k: -k.count):
      near = abs(k.x + 2.3) < 12.0 and abs(k.y) < 6.0
      if now - k.last > (LOST_UNSURE if k.count < SURE else LOST_CAMERA if set(k.seen) == {CAMERA} else LOST_NEAR if near else LOST):
        continue
      same = next((o for o in keep if self.miss(o, k.x, k.y, k.ahead, k.left, CLOSE) is not None), None)
      if same is None:
        keep.append(k)
        continue
      for source, t in k.seen.items():
        same.seen[source] = max(t, same.seen.get(source, -math.inf))
    self.vehicles = keep
    self.doubts(now)
