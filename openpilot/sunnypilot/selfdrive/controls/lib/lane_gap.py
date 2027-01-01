"""EV6: is there room in the lane to our left, for the time that a lane change takes. For auto_overtake.py.

The front radar and the corner radars report the same car as several points. Here they become one target each, followed over time, and that gives
what a single report cannot: whether it speeds up or brakes, whether it comes over from the third lane, and where it is when the radars lose it for a
moment. Three minutes in town (2027-01-01): both radars put the same car within 0.3 m of each other, in the middle.

Behind us: the distance of UN R171 (rear_guard.needed), for the speed that the other car will have when its driver reacts.
Ahead: how hard we would have to brake behind the car that is there. No lane change that ends in that.

What it cannot know: a car that no radar reports, above all one that is further behind than about 100 m.
"""
import math
from collections import deque

from openpilot.selfdrive.car.moving import ground_speed, turn_rate
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import CARS, CLOSEST, LANE, STANDING, WIDER, needed

GATE = 4.0, 1.5, 3.0     # m, m and m/s between a target and a report of it
LOST = 1.2               # s that a target goes on without a report
SURE = 0.1               # s that it is followed before it stops a lane change. It counts at once against beginning one
TREND = 1.0, 0.6         # s of reports for the trends, and the least
MAX_SPEED_UP, MAX_BRAKE = 2.5, 6.0  # m/s^2 that we believe
REACTS = 1.5             # s that the car behind goes on speeding up
ARRIVES = 10.0           # s in which nobody from behind may reach us when we begin
BEHIND = 1.0             # s of our own speed, the same
COMES_OVER, SIDEWAYS = 3.0, 0.4  # s ahead that we look for cars from the third lane, and m/s sideways that is no wobble
THIRD = 9.5              # m to the left
FOLLOW = 1.2             # s behind the car ahead there
TAKES = 3.0              # s that we come nearer to it before we are in its lane
SOFT, HARD = 1.0, 2.5    # m/s^2 that we may have to brake: to begin, and to go on
GAIN, GAIN_TIME = 2.0, 2.5  # m/s that it has to be faster than the car that holds us up, when it is nearer than that time
NEXT_TO = 10.0           # m ahead
STOPPED, MIDDLE, STOPPED_TIME = 80.0, 0.9, 0.4  # m ahead, m from the middle of that lane, s: something that stands there


def slope(points) -> float:
  n = len(points)
  mt, mv = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
  spread = sum((p[0] - mt) ** 2 for p in points)
  return sum((p[0] - mt) * (p[1] - mv) for p in points) / spread if spread > 1e-6 else 0.0


class Target:
  __slots__ = ("t", "first", "d", "side", "v", "speeds", "sides")

  def __init__(self, t, d, side, v, speed):
    self.t = self.first = t
    self.d, self.side, self.v = d, side, v  # m from our front bumper to its rear one, m to the left of the middle of our lane, m/s faster than us
    self.speeds, self.sides = deque([(t, speed)], maxlen=40), deque([(t, side)], maxlen=40)

  def see(self, t, d, side, v, speed):
    self.t, self.d, self.side, self.v = t, d, side, v
    for kept, value in ((self.speeds, speed), (self.sides, side)):
      kept.append((t, value))
      while t - kept[0][0] > TREND[0]:
        kept.popleft()

  def trend(self, kept) -> float:
    return slope(kept) if kept[-1][0] - kept[0][0] >= TREND[1] else 0.0


class LaneGap:
  def __init__(self):
    self.targets, self.t = [], -math.inf

  def update(self, points, v_ego, steering_deg, moved, t):
    """One radarTracks message. points: displayPoints. moved: m that we are to the left of the middle of our lane already"""
    if t <= self.t:
      return
    self.t = t
    turn = turn_rate(v_ego, steering_deg)
    bend = turn / max(v_ego, 1.0)
    seen = []
    for p in points:
      if p.measured and math.isfinite(p.dRel) and math.isfinite(p.yRel) and math.isfinite(p.vRel):
        side = p.yRel - bend * p.dRel ** 2 / 2 + moved
        if -1.0 < side < THIRD + WIDER * abs(p.dRel):
          seen.append((p.dRel, side, p.vRel, ground_speed(p.vRel, p.yRel, v_ego, turn)))
    pairs = []
    for i, (d, side, v, _) in enumerate(seen):
      for k in self.targets:
        miss = abs(d - k.d - k.v * (t - k.t)), abs(side - k.side), abs(v - k.v)
        if all(m < gate for m, gate in zip(miss, GATE, strict=True)):
          pairs.append((miss[0] + 2 * miss[1] + miss[2], i, k))
    used, taken = set(), set()
    for _, i, k in sorted(pairs, key=lambda q: q[0]):
      if i not in used:
        used.add(i)  # a second report of the same car is no second car
        if id(k) not in taken:
          taken.add(id(k))
          k.see(t, *seen[i])
    for i, one in enumerate(seen):
      if i not in used and not any(k.t == t and abs(k.d - one[0]) < GATE[0] and abs(k.side - one[1]) < GATE[1] and abs(k.v - one[2]) < GATE[2]
                                   for k in self.targets):
        self.targets.append(Target(t, *one))
    self.targets = [k for k in self.targets if t - k.t < LOST]

  def problem(self, v_ego, lead_speed, begin, now) -> str:
    """Why we cannot be in that lane. begin: before the lane change, where more is asked for than to go on with it"""
    for k in self.targets:
      if not begin and k.t - k.first < SURE - 1e-6:
        continue
      d, speed = k.d + k.v * (now - k.t), k.speeds[-1][1]
      room = WIDER * max(-d, 0.0)
      if abs(speed) < STANDING:
        if NEXT_TO < d < STOPPED and abs(k.side - sum(LANE) / 2) < MIDDLE and k.t - k.first > STOPPED_TIME:
          return "something stands there"
        continue
      if speed < 0.0:
        continue  # the other side of the road
      inside = LANE[0] - min(room, 0.8) < k.side < LANE[1] + room
      if not inside:
        sideways = k.trend(k.sides)
        inside = k.side > LANE[1] + room and sideways < -SIDEWAYS and k.side + sideways * COMES_OVER < LANE[1] and abs(d) < 60.0
        if not inside:
          continue
      trend = k.trend(k.speeds)
      if d < 0.0:
        v = k.v + min(max(trend, 0.0), MAX_SPEED_UP) * REACTS
        want = max(needed(v, v_ego), CLOSEST)
        if begin:
          want = max(want, BEHIND * v_ego, ARRIVES * v)
        if -d - CARS < want:
          return "car behind speeds up" if -d - CARS >= (max(needed(k.v, v_ego), BEHIND * v_ego, ARRIVES * k.v) if begin else needed(k.v, v_ego)) else "car behind"
      else:
        if d < NEXT_TO:
          return "car beside"
        there = max(speed + max(min(trend, 0.0), -MAX_BRAKE) * REACTS, 0.0)
        if begin and d < GAIN_TIME * v_ego and there < lead_speed + GAIN:
          return "no faster there"
        slower, free = v_ego - there, d - FOLLOW * there - (max(v_ego - there, 0.0) * TAKES if begin else 0.0)
        if slower > 0.5 and (free <= 0.0 or slower ** 2 / (2 * free) > (SOFT if begin else HARD)):
          return "slow car there"
    return ""
