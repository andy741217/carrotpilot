"""EV6: how far do we see along the road that we want to join, and who is there. For the rule of T junctions (t_junction.py).

The one list of all vehicles (allAround) says who is there and never how far it looks. So the limit of our view is worked out on its own, for each side: along
the middle of the lane there, up to the first place that a wall, a row of things or a standing car hides from the corner of our bumper.

It is never more than SEEN, the distance from where on crossing traffic was really reported, unless somebody who drives was just seen further off on that side.
An echo of a house further off proves nothing about a scooter there, so it doesn't count. And the corner radars hardly report what stands: a limit that is found
is real, that none was found means little. Only films can show how good this is.
"""
import math
from typing import NamedTuple

import numpy as np

from openpilot.system.mapweb.standing import NEED as SOLID, Standing

LEFT, RIGHT = "left", "right"
SEEN, MOST = 28.0, 60.0  # m to the side: standing at three junctions (2027-01-01), and the most that one who was seen further off can prove
PROVEN = 10.0            # s that it proves it
CORNER = 0.95            # m from our middle to the corner of the bumper
TOGETHER, WALL = 1.5, 2.0  # m between the points of one thing, and how long it has to be to hide somebody. A pole does not
THICK, CAR = 0.4, 1.5    # m around a point of a wall and around the middle of a standing car
STANDS = 1.0             # m/s
LANE = 3.0               # m ahead of our bumper, the middle of the lane there when nobody says better
EVERY = 0.4              # s
AHEAD, POINTS = 12.0, 250  # m, what is further ahead hides nobody who comes from the side, and the most points that there is time for
COUNTS = 0.6             # weight from which on somebody counts
FRONT_OR_CAMERA = 5      # of sources


class Target(NamedTuple):
  number: int
  x: float               # m ahead of our bumper, and to the left
  y: float
  ahead: float           # m/s over the ground
  left: float
  length: float
  weight: float          # 0 to 1: how much the sensors agree
  hidden: bool           # nobody sees it right now
  still: bool            # a standing car: nobody who comes, but he hides others


class View(NamedTuple):
  limit: float           # m to the side
  clear: float           # m of it where nothing unclear moves toward us
  edge: tuple | None     # (m ahead, m to the left) of what ends the view. None: nothing found, the limit is that of the radars


def weight(k) -> float:
  """One radar alone is worth what it says itself (trust, of 10). Seen by the front radar or the camera too it is worth more"""
  own = min(k.trust, 10) / 10
  return min(own + 0.6, 1.0) if k.sources & FRONT_OR_CAMERA else own


def compensation(limit, clear, speed, gap) -> float:
  """s of the gap that we can't see: limit, clear: m, speed: m/s of who may come. 40 m at 50 km/h are 2.9 s, so of 6.2 s there are 3.3 s missing"""
  return max(gap - min(limit, clear) / max(speed, 1.0), 0.0)


class Sight:
  def __init__(self):
    self.ground, self.last = Standing(), -math.inf
    self.targets, self.walls, self.proven = [], np.empty((0, 3)), {LEFT: (0.0, -math.inf), RIGHT: (0.0, -math.inf)}
    self.now = -math.inf

  def update(self, vehicles, still, v, turn, now):
    """Each time the list comes. still: allAround.still, in 0.1 m. turn: rad/s"""
    self.now = now
    self.ground.move(v, turn, now)
    for x, y in zip(still[::2], still[1::2], strict=True):
      self.ground.report(x / 10, y / 10, now)
    self.targets = [Target(k.number, k.x, k.y, k.ahead, k.left, k.length, weight(k) if k.sure else 0.0, not k.sources, math.hypot(k.ahead, k.left) < STANDS)
                    for k in vehicles]
    for t in self.targets:
      if t.weight >= COUNTS and not t.hidden and abs(t.left) > 2.0 and abs(t.left) > abs(t.ahead):
        side = LEFT if t.y > 0 else RIGHT
        if abs(t.y) >= self.proven[side][0] or now - self.proven[side][1] > PROVEN:
          self.proven[side] = min(abs(t.y), MOST), now
    if now - self.last >= EVERY:
      self.last = now
      self.ground.tidy(now)
      self.walls = self.find(now)

  def find(self, now):
    """What hides somebody: [(m ahead, m to the left, m around it)]"""
    points = [self.ground.ours(c[2] / c[4], c[3] / c[4]) for key, c in self.ground.cells.items() if c[0] >= SOLID and key not in self.ground.driven]
    points = sorted((p for p in points if -1.0 < p[0] < AHEAD and abs(p[1]) < MOST), key=lambda p: abs(p[1]))[:POINTS]
    points, out = np.array(points).reshape(-1, 2), []
    if len(points):
      near = np.hypot(*(points[:, None] - points[None]).transpose(2, 0, 1)) < TOGETHER
      left = np.ones(len(points), dtype=bool)
      while left.any():
        group = np.zeros(len(points), dtype=bool)
        group[int(np.argmax(left))] = True
        size = 0
        while size != (size := int(group.sum())):  # until nobody new is near
          group = near[group].any(axis=0)
        left &= ~group
        if math.hypot(*np.ptp(points[group], axis=0)) >= WALL:
          out.extend((x, y, THICK + 0.35) for x, y in points[group])
    out.extend((t.x, t.y, CAR) for t in self.targets if t.still and t.weight > 0.0 and t.length > 2.5)
    return np.array(out, dtype=float).reshape(-1, 3)

  def behind(self, x, y):
    """The first thing between our corner on that side and a place, or None"""
    if not len(self.walls):
      return None
    eye = np.array([0.0, math.copysign(CORNER, y)])
    way = np.array([x, y]) - eye
    far = max(float(np.hypot(*way)), 1e-6)
    way /= far
    q = self.walls[:, :2] - eye
    along, aside = q @ way, np.abs(q[:, 0] * way[1] - q[:, 1] * way[0])
    hit = np.flatnonzero((aside < self.walls[:, 2]) & (along > 0.3) & (along < far - self.walls[:, 2]))
    return tuple(float(a) for a in self.walls[hit[np.argmin(along[hit])], :2]) if len(hit) else None

  def get_targets(self):
    return self.targets

  def get_view_limit(self, direction, lane=LANE) -> View:
    """lane: m ahead of our bumper to the middle of the lane that is looked along"""
    sign = 1 if direction == LEFT else -1
    far, t = self.proven[direction]
    limit, edge = max(SEEN, far if self.now - t <= PROVEN else 0.0), None
    for d in np.arange(2.0, limit, 1.0):
      edge = self.behind(max(lane, 0.5), sign * float(d))
      if edge is not None:
        limit = float(d) - 1.0
        break
    unclear = [abs(t.y) for t in self.targets if t.weight < COUNTS and t.y * sign > 0 and t.left * sign < -2.0 and abs(t.left) > abs(t.ahead) and t.x > 0.0]
    return View(limit, min([limit, *unclear]), edge)
