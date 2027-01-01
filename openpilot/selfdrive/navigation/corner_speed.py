"""How fast a turn of the route is taken on the EV6: by its angle and the width of the two roads, and by how the last turns went.

navd works out the speed and sends it with the next maneuver, the planner slows down for it (route.py). Ev6_servo_learner watches the turn: when the
steering was at its limit, or the wheel far behind, the next one is slower. When it was easy, the next one is a little faster. Never faster than without
all this. Each junction of our own routes has its own memory, and a new one starts with what was learned on turns like it.
Only with Ev6CurveSlowdown at 3, and only where the driver lets openpilot slow down for turns.
"""
import importlib.util
import json
import math
import os
from pathlib import Path

import numpy as np

FILE = "/data/ev6_corner_speed.json"
NARROW, WIDE = 8.5, 14.0        # m of road as map_tiles.half_width gives it: 8.4 is a street with one lane each way
NARROW_SPEED = 15 / 3.6         # m/s, for 90 degrees. In 600 simulated turns on 6 m of road a right one is fine at 14, a left one often is not
LEAST = 15 / 3.6                # m/s, whatever was learned. The driver finds less too slow
ROOM = 15.0                     # m before and behind the corner where the roads are measured
NEAR, ALIGNED = 8.0, 30.0       # m, degrees: the road of the map that a stretch of the route is on
SETTLE, SETTLE_ROUGH = 12.0, 20.0  # m before the turn where its speed is reached. The distance of Google is rough
LOOK = 180.0                    # m: the map is loaded for 230 m around the car
SIDES = ("left", "right")

# learning: the factor on the speed
MIN_FACTOR, MAX_FACTOR = 0.7, 1.6
SLOWER, FASTER = 0.92, 1.04     # of the speed that the turn was driven at, of the factor
KINDS_STEP = 0.5                # what the turns of a kind learn from one of them
JUNCTIONS = 300
VERSION = 1


def kind_of(width) -> str:
  return "unknown" if width is None else "narrow" if width <= 10.0 else "middle" if width < WIDE else "wide"


def rule(base: float, angle, width) -> float:
  """base: what the turn is taken at without this, m/s, already for its angle. It stays on a wide road, and where the map does not know the road"""
  if width is None:
    return base
  share = min(max((width - NARROW) / (WIDE - NARROW), 0.0), 1.0)
  return base * (NARROW_SPEED + share * (6.3 - NARROW_SPEED)) / 6.3


def width_at(roads, spot, direction) -> float | None:
  """Width of the road of map_tiles.Roads that runs in this direction at a spot, both east / north, m"""
  best, width = NEAR, None
  for a, b in roads.spans:
    start, step = roads.center[a:b - 1], np.diff(roads.center[a:b], axis=0)
    length = np.hypot(step[:, 0], step[:, 1])
    t = np.clip(((spot - start) * step).sum(axis=1) / np.maximum(length ** 2, 1e-9), 0.0, 1.0)
    away = np.hypot(*(start + t[:, None] * step - spot).T)
    away[np.abs(step @ direction) < math.cos(math.radians(ALIGNED)) * length] = np.inf
    i = int(np.argmin(away))
    if away[i] < best:
      best, width = float(away[i]), 2.0 * float(roads.half[a + i])
  return width


def corner_width(roads, before, after) -> float | None:
  """The narrower of the two roads of a turn. before, after: the route into it and out of it, east / north in the frame of the roads"""
  widths = []
  for line in (before[::-1], after):
    steps = np.hypot(*np.diff(line, axis=0).T)
    far = np.concatenate(([0.0], np.cumsum(steps)))
    if far[-1] < 3.0:
      return None
    ends = [np.array([np.interp(s, far, line[:, k]) for k in (0, 1)]) for s in (min(ROOM, far[-1]) - 2.0, min(ROOM, far[-1]))]
    way = ends[1] - ends[0]
    widths.append(width_at(roads, ends[1], way / max(float(np.hypot(*way)), 1e-6)))
  return None if None in widths else min(widths)


def junction(longitude, latitude, course, side) -> str:
  """Name of a turn: the place to some 10 m, where it is entered from and the side"""
  return f"{longitude:.4f},{latitude:.4f},{round(course / 45) % 8},{side}"


class Memory:
  """{"kinds": {kind: factor}, "junctions": {name: [factor, turns]}}, the last used junction at the end"""
  def __init__(self, path=FILE):
    self.path, self.seen = path, None
    self.clear()

  def clear(self):
    self.kinds, self.junctions = {}, {}

  def load(self):
    """Again when the file changed. A file that is missing or damaged means that nothing is learned"""
    try:
      seen = os.stat(self.path).st_mtime_ns
    except OSError:
      seen = None
    if seen == self.seen:
      return
    self.seen = seen
    self.clear()
    if seen is None:
      return
    try:
      data = json.loads(Path(self.path).read_text())
      if data["version"] != VERSION:
        return
      self.kinds = {str(k): self.limit(f) for k, f in data["kinds"].items()}
      self.junctions = {str(k): [self.limit(f), int(n)] for k, (f, n) in data["junctions"].items()}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
      self.clear()

  def save(self):
    temporary = f"{self.path}.tmp"
    with open(temporary, "w") as f:
      json.dump({"version": VERSION, "kinds": self.kinds, "junctions": self.junctions}, f)
    os.replace(temporary, self.path)
    self.seen = os.stat(self.path).st_mtime_ns

  @staticmethod
  def limit(factor) -> float:
    factor = float(factor)
    if not math.isfinite(factor):
      raise ValueError("factor")
    return min(max(factor, MIN_FACTOR), MAX_FACTOR)

  def factor(self, kind, name) -> float:
    return self.junctions[name][0] if name in self.junctions else self.kinds.get(kind, 1.0)

  def learn(self, kind, name, wanted, driven, hard):
    """wanted: the speed that was asked for, m/s, with the factor of now. driven: the speed into the turn. hard: True, False, None = it says nothing"""
    now = self.factor(kind, name)
    new = now
    if hard:
      new = min(now, now * SLOWER * driven / wanted)
    elif hard is False and driven > 0.95 * wanted:  # slower than asked for shows nothing about the speed
      new = now * FASTER
    new = self.limit(max(new, 0.8 * now))  # one turn says so much and no more
    if kind:
      old = self.kinds.get(kind, 1.0)
      self.kinds[kind] = self.limit(old * (1.0 + KINDS_STEP * (new / now - 1.0)))
    if name:
      turns = self.junctions.pop(name, [now, 0])[1]
      self.junctions[name] = [new, turns + 1]
      while len(self.junctions) > JUNCTIONS:
        del self.junctions[next(iter(self.junctions))]


def speed(base, angle, width, memory, name) -> float:
  """m/s, at most base"""
  return min(max(rule(base, angle, width) * memory.factor(kind_of(width), name), LEAST), base)


# ---- how a turn went ----
BEGIN, END = 60.0, 30.0         # degrees of the wheel
LATE = 0.3                      # s that the wheel may be behind the model: it is asked that much early
AT_LIMIT, EASY_SHARE = 0.95, 0.8  # of the torque
LIMIT_TIME = 0.5                # s
FAR_BEHIND, EASY_BEHIND = 30.0, 18.0  # degrees beyond the time above
BEHIND_TIME = 0.3               # s
NEAREST, FARTHEST = -12.0, 35.0  # m from the maneuver where the turn begins
LONGEST = 15.0                  # s


class Watch:
  """Judges the turns of a route out of what the car and the controls say, left positive, in degrees at the wheel"""
  def __init__(self):
    self.asked, self.turn, self.last, self.wanted = None, None, None, []

  def ask(self, t, distance, side, wanted, kind, name):
    """The maneuver ahead, from each navInstruction that has a speed"""
    self.asked = (t, distance, side, wanted, kind, name)

  def update(self, t, angle, wanted_angle, share, v, steering, hand):
    """share: of the torque that there is. Returns (kind, name, wanted speed, driven speed, hard) when a turn is over"""
    if self.last is not None and not 0.0 < t - self.last < 0.5:
      self.turn, self.wanted = None, []
    dt, self.last = (t - self.last if self.last is not None else 0.0), t
    self.wanted.append((t, wanted_angle))
    while len(self.wanted) > 1 and self.wanted[1][0] <= t - LATE:
      self.wanted.pop(0)
    side = 1.0 if angle > 0 else -1.0
    if self.turn is None:
      if abs(angle) < BEGIN or not steering or self.asked is None:
        return None
      at, distance, name_of_side, wanted, kind, name = self.asked
      left = distance - v * (t - at)
      if t - at > 2.5 or not NEAREST < left < FARTHEST or name_of_side != ("left" if side > 0 else "right"):
        return None
      self.asked = None
      self.turn = {"since": t, "side": side, "v": v, "limit": 0.0, "behind": 0.0, "share": 0.0, "most": 0.0, "hand": 0.0, "what": (kind, name, wanted)}
    turn = self.turn
    if not steering or t - turn["since"] > LONGEST:  # the driver took over, or it is no turn
      self.turn = None
      return None
    side = turn["side"]
    behind = side * (self.wanted[0][1] - angle)
    into = side * share
    if behind > 0.0:  # the way back says little about the speed
      turn["share"], turn["most"] = max(turn["share"], into), max(turn["most"], behind)
      turn["limit"] += dt * (into >= AT_LIMIT)
      turn["behind"] += dt * (behind > FAR_BEHIND and not hand)
    turn["hand"] += dt * bool(hand)
    if side * angle > END:
      return None
    self.turn = None
    hard = turn["limit"] > LIMIT_TIME or turn["behind"] > BEHIND_TIME
    easy = turn["share"] < EASY_SHARE and turn["most"] < EASY_BEHIND and turn["hand"] < 0.3
    kind, name, wanted = turn["what"]
    return kind, name, wanted, turn["v"], True if hard else False if easy else None


# ---- the message between navd, the planner and the learner: a second entry of NavInstruction.allManeuvers ----
TYPE = "speed"


def entry(speed_, settle, kind, name) -> dict:
  return {"distance": float(speed_), "type": TYPE, "modifier": f"{settle:.0f}|{kind}|{name}"}


def read_entry(nav):
  """(m/s, settle, kind, name) or None"""
  for m in list(nav.allManeuvers)[1:2]:
    parts = m.modifier.split("|")
    if m.type == TYPE and len(parts) == 3 and parts[0].isdigit() and math.isfinite(m.distance) and m.distance > 0.0:
      return float(m.distance), float(parts[0]), parts[1], parts[2]
  return None


class Corners:
  """navd's part: the speed for the next turn. The map is read on a thread of its own, and without it the turn is taken as before"""
  def __init__(self, map_root, memory=None, log=lambda message: None):
    spec = importlib.util.spec_from_file_location("nav_map_tiles", Path(__file__).resolve().parents[1] / "ui/mici/onroad/map_tiles.py")
    tiles = importlib.util.module_from_spec(spec)  # by its path: its package would open a window
    spec.loader.exec_module(tiles)
    self.loader, self.memory = tiles.RoadLoader(Path(map_root) / "offline", log), memory or Memory()
    self.earth = tiles.EARTH

  def metres(self, points, roads):
    points = np.asarray(points, dtype=np.float64).reshape((-1, 2))
    north = math.radians(1) * self.earth
    return np.column_stack(((points[:, 0] - roads.lon) * north * math.cos(math.radians(roads.lat)), (points[:, 1] - roads.lat) * north))

  def near(self, position, distance):
    if -10.0 < distance < 400.0:
      self.loader.update(position[1], position[0])

  def route(self, base, before, after, angle, side, distance) -> dict:
    """before, after: the steps of the route at the turn, longitude and latitude"""
    self.memory.load()
    roads, width = self.loader.roads, None
    lines = [np.asarray(x, dtype=np.float64).reshape((-1, 2)) for x in (before, after)]
    corner, scale = lines[1][0], math.cos(math.radians(lines[1][0][1]))
    if roads is not None and distance < LOOK:
      width = corner_width(roads, *(self.metres(x, roads) for x in lines))
    way = corner - lines[0][max(len(lines[0]) - 2, 0)]
    course = math.degrees(math.atan2(way[0] * scale, way[1])) % 360
    name = junction(*corner, course, side)
    return entry(speed(base, angle, width, self.memory, name), SETTLE, kind_of(width), name)

  def ahead(self, base, position, course, side, distance) -> dict:
    """Google says neither where nor how: the road that the car is on, and the one that leaves it on that side about there"""
    self.memory.load()
    roads, width = self.loader.roads, None
    if roads is not None and course is not None and distance < 60.0:
      a = math.radians(course)
      way = np.array([math.sin(a), math.cos(a)])
      here = self.metres(position, roads)[0]
      out = np.array([-way[1], way[0]]) * (1 if side == "left" else -1)
      own = width_at(roads, here, way)
      others = [w for s in (0.0, -6.0, 6.0, -12.0, 12.0) if (w := width_at(roads, here + way * (distance + s) + out * ROOM, out)) is not None]
      width = min(own, others[0]) if own is not None and others else None
    return entry(speed(base, None, width, self.memory, ""), SETTLE_ROUGH, kind_of(width), "")
