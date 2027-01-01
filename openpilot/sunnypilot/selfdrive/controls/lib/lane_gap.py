"""EV6: is there room in the lane to our left, for the time that a lane change takes. For auto_overtake.py.

The vehicles come from the one list (allAround). Followed over time it says what a single report cannot: whether one speeds up or brakes, whether it
comes over from the third lane, and where it is when the radars lose it for a moment. Three minutes in town (2027-01-01): both radars put the same car
within 0.3 m of each other, in the middle.

Behind us: the distance of UN R171 (rear_guard.needed), for the speed that the other car will have when its driver reacts.
Ahead: how hard we would have to brake behind the car that is there. No lane change that ends in that.

What it cannot know: a car that no radar reports, above all one that is further behind than about 100 m.
"""
import math
from collections import deque

from openpilot.selfdrive.car.around import REAR
from openpilot.selfdrive.car.moving import ground_speed, turn_rate
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import CARS, CLOSEST, LANE, STANDING, WIDER, needed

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


def along(road, d) -> float:
  """m to the left that the road is at d ahead. road: (m ahead, m to the left), the nearest first"""
  for (x0, y0), (x1, y1) in zip(road, road[1:], strict=False):
    if d <= x1:
      return y0 + (y1 - y0) * (d - x0) / max(x1 - x0, 1e-3)
  return road[-1][1]


class Target:
  __slots__ = ("t", "first", "sure", "d", "side", "v", "speed", "accel", "sides")

  def __init__(self, t):
    self.first, self.sides = t, deque(maxlen=40)

  def see(self, t, k, d, side, v):
    self.t, self.sure, self.d, self.side, self.v = t, k.sure, d, side, v  # m from our front bumper to its rear one, m to the left, m/s faster than us
    self.speed, self.accel = k.ahead, k.accel
    self.sides.append((t, side))
    while t - self.sides[0][0] > TREND[0]:
      self.sides.popleft()

  def sideways(self) -> float:
    return slope(self.sides) if self.sides[-1][0] - self.sides[0][0] >= TREND[1] else 0.0


class LaneGap:
  def __init__(self):
    self.targets, self.t = {}, -math.inf
    self.stands = None  # since when something stands in that lane that is no vehicle: cones, a barrier

  def update(self, vehicles, v_ego, steering_deg, moved, t, points=(), road=None):
    """One allAround message. moved: m that we are to the left of the middle of our lane already. points: of radarTracks, for what stands there. road: how it
    runs ahead of us (along), for these: while we change lanes we do not point along it. Without it, by the steering wheel"""
    if t <= self.t:
      return
    self.t = t
    bend = turn_rate(v_ego, steering_deg) / max(v_ego, 1.0)
    targets = {}
    for k in vehicles:
      d = k.x - REAR
      side = k.y - bend * d ** 2 / 2 + moved
      if -1.0 < side < THIRD + WIDER * abs(d) and math.isfinite(k.ahead):
        one = targets[k.number] = self.targets.get(k.number) or Target(t)
        one.see(t, k, d, side, k.ahead - v_ego)
    self.targets = targets
    turn = bend * max(v_ego, 1.0)
    blocked = any(p.measured and str(p.radarSource) == "frontRadar" and NEXT_TO < p.dRel < STOPPED and
                  abs(p.yRel - (along(road, p.dRel) if road else bend * p.dRel ** 2 / 2) + moved - sum(LANE) / 2) < MIDDLE and
                  abs(ground_speed(p.vRel, p.yRel, v_ego, turn)) < STANDING for p in points)
    self.stands = None if not blocked else t if self.stands is None else self.stands

  def problem(self, v_ego, lead_speed, begin, now) -> str:
    """Why we cannot be in that lane. begin: before the lane change, where more is asked for than to go on with it"""
    if self.stands is not None and self.t - self.stands > STOPPED_TIME:
      return "something stands there"
    for k in self.targets.values():
      if not begin and not k.sure:
        continue
      d, speed = k.d + k.v * (now - k.t), k.speed
      room = WIDER * max(-d, 0.0)
      if abs(speed) < STANDING:
        if NEXT_TO < d < STOPPED and abs(k.side - sum(LANE) / 2) < MIDDLE and k.t - k.first > STOPPED_TIME:
          return "something stands there"
        continue
      if speed < 0.0:
        continue  # the other side of the road
      inside = LANE[0] - min(room, 0.8) < k.side < LANE[1] + room
      if not inside:
        sideways = k.sideways()
        inside = k.side > LANE[1] + room and sideways < -SIDEWAYS and k.side + sideways * COMES_OVER < LANE[1] and abs(d) < 60.0
        if not inside:
          continue
      trend = k.accel
      if d < 0.0:
        v = k.v + min(max(trend, 0.0), MAX_SPEED_UP) * REACTS
        want = max(needed(v, v_ego), CLOSEST)
        if begin:
          want = max(want, BEHIND * v_ego, ARRIVES * v)
        if -d - CARS < want:
          steady = needed(k.v, v_ego)
          if begin:
            steady = max(steady, BEHIND * v_ego, ARRIVES * k.v)
          return "car behind speeds up" if -d - CARS >= steady else "car behind"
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
