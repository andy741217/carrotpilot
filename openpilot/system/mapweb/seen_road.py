"""The road of the vision page as the car sees it itself, without any map and without lanes: a surface from its left edge to its right one.

The driving model sees the edges ahead of us. They are carried along while we drive, so the road beside and behind us is the one that we saw before, and a
single bad picture hardly moves it. Where the radars know a guard rail (standing.py), the road ends at the rail: that is measured and the picture is not.

Display only. The surface is where the road seems to be, not where nothing stands.
"""
import math

import numpy as np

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
