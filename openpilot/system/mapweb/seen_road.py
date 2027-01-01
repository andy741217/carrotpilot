"""The road of the vision page as the car sees it itself, without any map and without lanes: a surface from its left edge to its right one.

The driving model sees the edges ahead of us. They are carried along while we drive, so the road beside and behind us is the one that we saw before, and a
single bad picture hardly moves it. Where the radars know a guard rail (standing.py), the road ends at the rail: that is measured and the picture is not.

Rule of the driver (2027-01-02): wherever something drives there has to be a road. Each vehicle that is drawn and not parked lays its own (Driven), along
where it went and a little ahead of it: slip roads, the other half of a motorway, a road that crosses ours. Keep to this in all that is built here.

Display only. The surface is where the road seems to be, not where nothing stands.
"""
import itertools
import math

import numpy as np

from openpilot.system.mapweb.standing import straighten

STEP = 3.0
AT = np.arange(-42.0, 97.0, STEP)  # m ahead of our front bumper
AXLE = 3.75          # m from our rear axle, around which we turn, to the front bumper
SEEN = 75.0          # m ahead that the picture is good for
SURE = 1.6           # m: an edge that is less sure than this is none
NEAREST, WIDEST = 1.5, 16.0  # m to the side
USUAL = 5.5          # m, until one has been seen
TIME = 0.35          # s in which a sure edge close by is taken over, at the least
RAIL = 0.35          # m from the edge to the rail
RAIL_OUT, RAIL_IN = 2.5, 6.0  # m that a rail may stand outside or inside of the edge that is seen, and still ends the road
EVEN = 4               # places to each side over which an edge is evened out for the eye
SOFT = np.hanning(2 * EVEN + 3)[1:-1] / np.hanning(2 * EVEN + 3)[1:-1].sum()
PACE, WAY = 3.0, 90.0  # m between the places of the way ahead, and how long it is

HALF = 1.9           # m from the middle of a vehicle to the edge of its road
REACHES = 18.0       # m that its road goes on ahead of it, and behind it as long as nobody has seen where it came from
EVERY, KEPT = 3.0, 12.0  # m between the places that are kept, and s that they stay when the vehicle is gone
JUMPS = 9.0, 3.5     # m along and across that is another vehicle with the same number
JOINS = 3.5          # m: a gap to our road that is less is road too, unless a rail stands in it
FROM, TO, MOST = -60.0, 125.0, 16  # m, and how many
MIDDLE = 2.1         # m from the end of a vehicle that the page gets to its middle
LAID = 0.2           # s


class Driven:
  """The roads under the vehicles, on the ground of standing.py"""
  def __init__(self):
    self.ways = {}  # number -> [places, last seen, direction, where it is]
    self.made, self.id, self.out = -math.inf, 0, []

  def reset(self):
    self.ways, self.out = {}, []

  def update(self, vehicles, ground, road, rails, now) -> dict:
    """vehicles: (number, m ahead to its nearer end, m to the left, which way it points in rad). ground: Standing. road: of SeenRoad or None.
    rails: as there"""
    fresh = False
    for number, d, lat, angle in vehicles:
      here = ground.place(d + MIDDLE, lat)
      way = self.ways.get(number)
      if way is not None:
        dx, dy = here[0] - way[3][0], here[1] - way[3][1]
        c, s = math.cos(way[2]), math.sin(way[2])
        if abs(dy * c - dx * s) > JUMPS[1] or abs(dx * c + dy * s) > JUMPS[0] + 60.0 * (now - way[1]):
          way = None
        else:
          fresh |= abs(dx * c + dy * s) > JUMPS[0] / 2  # it has jumped, and its road has to be there at once
      if way is None:
        way = self.ways[number] = [[here], now, 0.0, here]
        fresh = True
      elif math.hypot(here[0] - way[0][-1][0], here[1] - way[0][-1][1]) >= EVERY:
        way[0].append(here)
      way[1:] = now, ground.heading + angle, here
    if fresh or now - self.made >= LAID:
      self.made, self.id = now, self.id + 1
      self.ways = {number: way for number, way in self.ways.items() if now - way[1] < KEPT}
      laid = [q for q in (self.lay(way, ground, road, rails) for way in self.ways.values()) if q is not None]
      self.out = [q for _, q in sorted(laid, key=lambda q: q[0])[:MOST]]
    return {"id": self.id, "ways": self.out}

  def lay(self, way, ground, road, rails):
    """(m from us, [x, y, m to its left edge, m to its right edge, ...]) on the ground, or None when our own road is there already"""
    places, _, heading, here = way
    places = [p for p in places if FROM < ground.ours(*p)[0] < TO]
    way[0] = places or [here]
    even = [tuple(sum(p[i] for p in near) / len(near) for i in (0, 1)) for near in (places[max(k - 2, 0):k + 3] for k in range(len(places)))]
    c, s = math.cos(heading), math.sin(heading)
    line = [p for p in even if (here[0] - p[0]) * c + (here[1] - p[1]) * s > EVERY / 2]
    length = math.hypot(here[0] - line[0][0], here[1] - line[0][1]) if line else 0.0
    if length < REACHES:
      first, behind = line[0] if line else here, REACHES - length
      line = [(first[0] - c * behind, first[1] - s * behind), *line]
    line = straighten([*line, here, (here[0] + c * REACHES, here[1] + s * REACHES)], 0.25)
    # again a place every few m, where the road beside it is looked at
    out, covered, near = [], True, math.inf
    for (x0, y0), (x1, y1) in itertools.pairwise(line):
      n = max(math.ceil(math.hypot(x1 - x0, y1 - y0) / (2 * EVERY)), 1)
      for k in range(n):
        out.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    out.append(line[-1])
    flat, alike = [], abs(math.sin(heading - ground.heading)) < 0.35
    for a, b in out:
      x, y = ground.ours(a, b)
      near = min(near, math.hypot(x, y))
      sides = [HALF, HALF]
      if road is not None and AT[0] <= x <= AT[-1]:
        q = (x - AT[0]) / STEP
        k = min(int(q), len(AT) - 2)
        left, right = (edge[k] + (edge[k + 1] - edge[k]) * (q - k) for edge in road["edges"])
        covered &= right + HALF - 0.4 < y < left - HALF + 0.4
        for i, gap in ((1, y - HALF - left), (0, right - y - HALF)):  # it is at the left of our road, at the right of it
          edge = left if i else right
          if alike and 0.0 < gap < JOINS and not any(p[0][0] <= x <= p[-1][0] and
                                                     min(edge, y) < np.interp(x, [r[0] for r in p], [r[1] for r in p]) < max(edge, y) for p in rails):
            sides[i] += gap + 0.5
      else:
        covered = False
      flat += [round(a, 1), round(b, 1), round(sides[0], 1), round(sides[1], 1)]
    for i in (2, 3):  # evened out, and never less than what it needs
      widths = flat[i::4]
      flat[i::4] = [round(max(sum(w) / len(w), HALF), 1) for w in (widths[max(k - 2, 0):k + 3] for k in range(len(widths)))]
    return None if covered else (near, flat)


class SeenRoad:
  def __init__(self):
    self.sides, self.t = None, None  # m to the left: [left edge, right edge] at AT

  def update(self, edges, stds, rails, v, turn, now, camera):
    """edges: [(x, y to the right)] of modelV2, left and right, or None. rails: lines of (m ahead, m to the left). turn: rad/s.
    camera: m from the camera to our front bumper. Returns what the page gets, or None as long as nothing has been seen"""
    dt = 0.0 if self.t is None else now - self.t
    self.t = now
    if not 0.0 <= dt < 1.0:
      self.sides, dt = None, 0.0
    if self.sides is not None:
      for side in self.sides:  # the ground moves back below us, and turns against us
        side[:] = np.interp(AT + v * dt, AT, side) - turn * dt * (AT + AXLE)
    seen = [None, None] if edges is None else [self.picture(*edge, std, sign, camera) for edge, std, sign in zip(edges, stds, (1, -1), strict=True)]
    if self.sides is None:
      if all(s is None for s in seen):
        return None
      dt = 9.0
      self.sides = [np.full(len(AT), sign * USUAL) for sign in (1, -1)]
      for side, new in zip(self.sides, seen, strict=True):
        if new is not None:
          side[:] = new[0][np.argmax(AT >= 0.0)]  # behind us: as beside us
    for i, sign in enumerate((1, -1)):
      side = self.sides[i]
      end = self.rail(side, sign, rails)
      rail = np.isfinite(end)
      if seen[i] is not None:
        new, std = seen[i]
        ahead = (AT >= 0.0) & (AT <= SEEN)
        part = np.minimum(dt / (TIME * (1.0 + (std / 0.5) ** 2) * (1.0 + np.maximum(AT, 0.0) / 40.0)), 1.0)
        pictured = ahead & ~rail
        side[pictured] += (part * (new - side))[pictured]
        side[AT > SEEN] = side[ahead][-1] + (side[AT > SEEN] - side[ahead][-1]) * max(1.0 - dt, 0.0)
      side[rail] += (sign * end[rail] - side[rail]) * min(dt / TIME, 1.0)
      side[:] = sign * np.clip(sign * side, NEAREST, WIDEST)
    return {"from": AT[0], "step": STEP, "edges": [[round(float(y), 2) for y in np.convolve(np.pad(side, EVEN, "edge"), SOFT, "valid")]
                                                   for side in self.sides]}

  @staticmethod
  def picture(x, y, std, sign, camera):
    if len(x) < 2 or len(x) != len(y) or not std < SURE:
      return None
    new = np.interp(AT, np.asarray(x, dtype=float) - camera, -np.asarray(y, dtype=float))
    return (new, std) if np.isfinite(new).all() and NEAREST - 1.0 < sign * new[np.argmax(AT >= 0.0)] < 2 * WIDEST else None

  @staticmethod
  def rail(side, sign, rails):
    """m to that side to the nearest rail that ends the road, inf where there is none"""
    end = np.full(len(AT), np.inf)
    for line in rails:
      xs, ys = [p[0] for p in line], [p[1] * sign for p in line]
      here = (AT >= xs[0]) & (AT <= xs[-1])
      y = np.interp(AT, xs, ys) - RAIL
      fits = here & (y > NEAREST) & (y - sign * side < RAIL_OUT) & (sign * side - y < RAIL_IN)
      end[fits] = np.minimum(end[fits], y[fits])
    return end


def way(x, y, camera) -> list | None:
  """The way that the driving model means to go, as the page wants it: [m ahead], [m to the left], every PACE m along it. x, y: modelV2.position"""
  if len(x) < 2 or len(x) != len(y):
    return None
  x, y = np.asarray(x, dtype=float), -np.asarray(y, dtype=float)
  if not (np.isfinite(x).all() and np.isfinite(y).all()):
    return None
  s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y))))) - camera
  at = np.arange(0.0, min(WAY, s[-1]) + 1e-6, PACE)
  if len(at) < 2 or not math.isfinite(s[-1]):
    return None
  return [[round(float(q), 2) for q in np.interp(at, s, values)] for values in (x - camera, y)]
