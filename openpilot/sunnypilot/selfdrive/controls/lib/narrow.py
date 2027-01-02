"""EV6: how much room is there on both sides of our way, and how fast would one drive through there. It only writes that down (allAround.narrow), nothing reads
it: neither the planner nor a display. First the logs and the films have to show that it would be right.

What stands beside the road comes from the standing reports of all radars, kept on the ground while we drive over it (mapweb/standing.py), and from the
vehicles of the one list that stand. Our way is that of the driving model. In an alley the wheel is turned all the time: 10 m ahead, where it points to was
1.8 m off the way that we really took, and the model 0.3 m (2027-01-01, a minute in an alley). Without the model it is where the wheel points to.

Against the room that a depth network saw in the film of that minute this is half a metre off, sometimes two: too much to drive by.

What it cannot know: how high something is, so what seems to stand in the middle of our way is left out here, it may be a sign above the road. And what no
radar reports: "room" only means that nothing was seen there. So this may one day make us slower, and never faster.
"""
import math

import numpy as np

from openpilot.selfdrive.car.all_around import AXLE, CAMERA
from openpilot.selfdrive.car.moving import STEER_TO_CURVE, turn_rate
from openpilot.system.mapweb.standing import NEED, Standing

HALF = 1.05            # m from the middle of our car to the outside of its mirrors
MIDDLE = 0.7           # m, closer to the middle of our way is a sign above it or something else that this is not for
NEAR, FAR = 1.0, 40.0  # m ahead
BEND = 0.5             # rad that our way may turn up to there: in a tight turn the wheel doesn't tell yet where we will go
CLOSE = 20.0           # m ahead for the room on one side
KEPT = 50.0, 8.0       # m ahead and to the side that are remembered at all
SIDE = 4.5             # m to the side, further off is of no interest
EVERY = 0.09           # s
TOGETHER = 6.0         # m along the road: that near to each other, left and right are one narrow place
SLOW, FAST = 5 / 3.6, 60 / 3.6  # m/s, the speeds for which it is meant
WIDTHS = {0: 0.9, 1: 1.25, 2: 0.9, 3: 0.4}  # m, half of a vehicle by its kind
PARKED = 1.0           # m/s
ROOM = 0.6, 3.0        # m, left and right together
SPEED = 15 / 3.6, 50 / 3.6  # m/s for that room
MOST, LEAST = 1.0, 0.2  # m/s^2: the most that would be asked for, and what is not worth it
SETTLED = 1.0          # s that we would want to have the speed before we are there


def speed_for(room) -> float | None:
  """m/s for the room on both sides together. None: no reason to slow down"""
  if room >= ROOM[1]:
    return None
  share = max(room - ROOM[0], 0.0) / (ROOM[1] - ROOM[0])
  return SPEED[0] + share * (SPEED[1] - SPEED[0])


def ease(distance, speed, v_ego) -> float:
  """m/s^2 to have that speed there, 0 when it is not worth it"""
  if speed >= v_ego:
    return 0.0
  need = (v_ego ** 2 - speed ** 2) / (2 * max(distance - SETTLED * speed, 1.0))
  return -min(need, MOST) if need > LEAST else 0.0


class Narrow:
  def __init__(self):
    self.ground, self.cleaned, self.looked = Standing(), -math.inf, -math.inf
    self.show = None  # (m ahead, m of room left, m right, m/s, m/s^2) of the place that asks for most, or None
    self.sides = math.nan, math.nan  # m of room to the left and to the right within CLOSE, whatever the other side is like. nan: nothing seen

  def update(self, standing, vehicles, v_ego, steering_deg, now, way=None):
    """standing: [(m ahead, m to the left)] of this cycle. vehicles: allAround.vehicles. way: ([m ahead of our bumper], [m to the left]) of the model"""
    self.ground.move(v_ego, turn_rate(v_ego, steering_deg), now)
    if v_ego > FAST:  # not for this, and it costs time
      self.show, self.sides = None, (math.nan, math.nan)
      self.ground.cells, self.ground.driven = {}, {}
      return
    curve = steering_deg * STEER_TO_CURVE
    for x, y in standing:
      if x < KEPT[0] and abs(y - curve * (x + AXLE) ** 2 / 2) < KEPT[1]:
        self.ground.report(x, y, now)
    for k in vehicles:
      if k.sure and k.sources and k.x < KEPT[0] and abs(k.y) < KEPT[1] and math.hypot(k.ahead, k.left) > 5.0:
        self.ground.drives(k.x, k.y, k.length, now)
    if now - self.looked < EVERY:
      return
    self.looked = now
    if now - self.cleaned > 0.2:
      self.cleaned = now
      self.ground.tidy(now)
    self.show, self.sides = None, (math.nan, math.nan)
    if v_ego > SLOW:
      found = self.beside(vehicles, curve, way)
      self.show = self.look(found, v_ego)
      self.sides = tuple(min((max(side * y - HALF, 0.0) for x, y in found if x < CLOSE and side * y > 0), default=math.nan) for side in (1, -1))

  def beside(self, vehicles, curve, way=None):
    """What stands along our way: [(m ahead, m from its middle, positive to the left)]"""
    if way is not None and len(way[0]) > 1:
      far = min(FAR, way[0][-1])

      def off(x, y):
        return y - float(np.interp(x, *way))
    else:
      far = min(FAR, BEND / max(abs(curve), 1e-6))

      def off(x, y):
        return y - curve * (x + AXLE) ** 2 / 2
    found = []
    for key, cell in self.ground.cells.items():
      if cell[0] >= NEED and key not in self.ground.driven:
        x, y = self.ground.ours(cell[2] / cell[4], cell[3] / cell[4])
        found.append((x, off(x, y)))
    for k in vehicles:
      if k.sure and math.hypot(k.ahead, k.left) < PARKED:
        # the camera reports the middle of a car. Of what only a radar reports, often a wall, it is the side that we see
        half = WIDTHS.get(k.kind, 0.9) if k.sources & CAMERA else 0.0
        for d in (-k.length / 2, k.length / 2):
          side = off(k.x + d, k.y)
          if abs(side) > MIDDLE + half:
            found.append((k.x + d, side - math.copysign(half, side)))
    return [(x, y) for x, y in found if NEAR < x < far and MIDDLE < abs(y) < SIDE]

  @staticmethod
  def look(found, v_ego):
    worst = None
    for x, y in found:
      across = [abs(b) for a, b in found if b * y < 0 and abs(a - x) < TOGETHER]
      if not across:
        continue
      here, there = max(abs(y) - HALF, 0.0), max(min(across) - HALF, 0.0)
      speed = speed_for(here + there)
      if speed is None:
        continue
      want = ease(x, speed, v_ego)
      if worst is None or (want, speed) < (worst[4], worst[3]):
        worst = (x, here, there, speed, want) if y > 0 else (x, there, here, speed, want)
    return worst
