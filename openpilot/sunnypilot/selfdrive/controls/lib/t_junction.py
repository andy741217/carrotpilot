"""EV6, a rule of the decision layer: what to do at a T junction. junction_control.py drives by it where the driver switched that on. See T_JUNCTION.md.

Three questions, each for the one who can answer it:
  where   the map: how far the next junction is, how many roads meet there and whether ours ends. With the error of GPS, so good for slowing down in
          time, and never for the place to stop at
  who     the one list of all vehicles (allAround): who comes, and when he is there. Its distances are measured from our bumper. And sight.py: how far we see
  may I   the driver. A turn into a main road takes a gap of 6 to 7 s, at 50 km/h that is 90 m, and the corner radars have crossing traffic from some 28 m on.
          What we can't see of the gap is added to it, so that whoever we do see counts earlier. It says "somebody comes" and it never says "free"

It can only ask for less speed or for waiting. A traffic light is not known, so a stop is only asked for where control says so or where somebody comes.
"""
import math
from typing import NamedTuple

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.sight import COUNTS, SEEN, compensation, weight

# ---- where ----
AHEAD = 120.0            # m that we look along our road
STEP = 1.0               # m
ON_ROAD, ALIGNED = 4.0, 40.0  # m beyond its edge, degrees: the road that we are on
TOUCH = 2.5              # m, roads that meet
OTHER_HALF = 12.0        # m, the second carriageway of a divided road belongs to the same junction
RING = 15.0, 18.0        # m around the junction where the directions of its roads are taken
SAME = 40.0              # degrees, directions closer together are one road
STRAIGHT = 40.0          # degrees, the way on
SIDEWAYS = 40.0, 145.0   # degrees, a road to the side

STEM, THROUGH = "stem", "through"  # our road ends here, or another one ends at ours
LEFT, RIGHT, ON = "left", "right", "straight"


class Junction(NamedTuple):
  distance: float        # m from the middle of our front bumper to where the roads meet, by the map
  edge: float            # m to the near edge of the road that we cross or join. For THROUGH the edge of the side road
  roads: int             # how many directions, ours too
  role: str | None       # STEM, THROUGH, None: no T
  side: str | None       # THROUGH: where the other road is
  own_lanes: int
  other_lanes: int
  own_half: float        # m, half of our road


class Map:
  """The roads of map_tiles.Roads as points that lie STEP apart"""
  def __init__(self, roads):
    points, road, self.kinds, self.half = [], [], roads.kinds, []
    for i, (a, b) in enumerate(roads.spans):
      line = roads.center[a:b]
      far = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(line, axis=0).T))))
      at = np.linspace(0.0, far[-1], max(int(far[-1] / STEP), 1) + 1)
      points.append(np.column_stack([np.interp(at, far, line[:, k]) for k in (0, 1)]))
      road.append(np.full(len(at), i))
      self.half.append(float(roads.half[a]))
    self.points = np.vstack(points) if points else np.empty((0, 2))
    self.road = np.concatenate(road) if road else np.empty(0, dtype=int)
    self.lines = points

  def own(self, spot, way):
    """(road, its points from us on in our direction) or None"""
    best, found = math.inf, None
    for i, line in enumerate(self.lines):
      away = np.hypot(*(line - spot).T)
      k = int(np.argmin(away))
      if away[k] > self.half[i] + ON_ROAD or away[k] >= best:
        continue
      run = line[min(k + 2, len(line) - 1)] - line[max(k - 2, 0)]
      along = float(run @ way) / max(float(np.hypot(*run)), 1e-6)
      if abs(along) < math.cos(math.radians(ALIGNED)) or (self.kinds[i][2] and along < 0.0):  # also not against a one-way road
        continue
      best, found = float(away[k]), (i, line[k:] if along > 0.0 else line[k::-1])
    return found

  def arms(self, spot):
    """Directions that leave a junction, each once: [(radians, road)]"""
    away = np.hypot(*(self.points - spot).T)
    found = []
    for i in np.unique(self.road[away < OTHER_HALF]):
      mine = self.road == i
      if away[mine].min() > (OTHER_HALF if self.kinds[i][2] else TOUCH):
        continue
      for p in self.points[mine & (away > RING[0]) & (away < RING[1])]:
        found.append((math.atan2(*(p - spot)[::-1]), int(i)))
    groups = []
    for a, i in sorted(found):
      if groups and a - groups[-1][-1][0] < math.radians(SAME):
        groups[-1].append((a, i))
      else:
        groups.append([(a, i)])
    if len(groups) > 1 and groups[0][0][0] + 2 * math.pi - groups[-1][-1][0] < math.radians(SAME):
      groups[0] = [(a - 2 * math.pi, i) for a, i in groups.pop()] + groups[0]
    return [((g[0][0] + g[-1][0]) / 2, g[0][1]) for g in groups]

  def next(self, spot, course) -> Junction | None:
    """The next place where three roads or more meet. spot: our bumper, east / north, m. course: degrees from north. None: nothing within AHEAD, or we
    are not on a road of the map, which is not the same as no junction: see known()"""
    spot, way = np.asarray(spot, dtype=float), np.array([math.sin(math.radians(course)), math.cos(math.radians(course))])
    gone, used = 0.0, set()
    while gone < AHEAD:
      found = self.own(spot, way)
      if found is None or found[0] in used:
        return None
      i, line = found
      used.add(i)
      line = line[:int((AHEAD - gone) / STEP) + 1]
      others = self.points[self.road != i]
      others = others[np.hypot(*(others - line[len(line) // 2]).T) < AHEAD]
      near = np.array([np.hypot(*(others - p).T).min() if len(others) else math.inf for p in line])
      k = 0
      while k < len(line):
        if near[k] > TOUCH:
          k += 1
          continue
        end = k
        while end + 1 < len(line) and near[end + 1] <= TOUCH:
          end += 1
        m = k + int(np.argmin(near[k:end + 1]))
        junction = self.judge(i, line, m, gone + m * STEP)
        if junction is not None:
          return junction
        k = end + 1
      if len(line) < 3:
        return None
      gone += (len(line) - 1) * STEP  # the same street goes on as another piece
      way = line[-1] - line[-3]
      way = way / max(float(np.hypot(*way)), 1e-6)
      spot = line[-1] + way * 2.0
      gone += 2.0
    return None

  def judge(self, i, line, m, distance) -> Junction | None:
    arms = self.arms(line[m])
    if len(arms) < 3:
      return None
    way = line[m] - line[max(m - 10, 0)] if m >= 3 else line[min(m + 3, len(line) - 1)] - line[m]
    ours = math.atan2(way[1], way[0])
    turns = [(math.degrees((a - ours + math.pi) % (2 * math.pi) - math.pi), road) for a, road in arms]  # left positive
    back = max(turns, key=lambda t: abs(t[0]))
    rest = [t for t in turns if t is not back]
    on = [t for t in rest if abs(t[0]) < STRAIGHT]
    sides = [t for t in rest if SIDEWAYS[0] <= abs(t[0]) <= SIDEWAYS[1]]
    role = side = None
    if len(turns) == 3 and abs(back[0]) > SIDEWAYS[1]:
      if len(sides) == 2 and sides[0][0] * sides[1][0] < 0:
        role = STEM
      elif len(on) == 1 and len(sides) == 1:
        role, side = THROUGH, LEFT if sides[0][0] > 0 else RIGHT
    other = max(sides or rest, key=lambda t: self.half[t[1]])
    return Junction(distance, distance - self.half[other[1]] / max(abs(math.sin(math.radians(other[0]))), 0.5), len(turns), role, side, self.kinds[i][0],
                    self.kinds[other[1]][0], self.half[i])


# ---- who and may I ----
NONE, PASS, SLOW, LOOK, YIELD, HOLD, CREEP, GO, LATE = "none", "pass", "slow", "look", "yield", "hold", "creep", "go", "late"
LIGHT, STOP, GIVE_WAY = "light", "stop", "give way"  # control, None: not known

NEED = {(STEM, RIGHT): 6.2, (STEM, LEFT): 7.1, (THROUGH, LEFT): 4.1}  # s of a gap, the base values of the Highway Capacity Manual for two lanes
SEEN_FRONT = 80.0        # m for somebody who comes toward us
ERROR = 5.0              # m, of our place on the map
TURN_SPEED = 15 / 3.6    # m/s at the junction: the driver finds less too slow
GIVE_WAY_SPEED = 10 / 3.6
ALLEY, ALLEY_SPEED = 4.3, 30 / 3.6  # m, half of a road with a lane each way, and m/s past a side road there
EASE = 0.8               # m/s^2 on the way to that speed
NEAR = 25.0              # m before the edge: from there on traffic counts
AT_EDGE = 12.0           # m, standing within that means standing at the junction
ROLLING = 0.5            # m/s, less is standing
HALF = 1.2               # m, half of our car with some air
KEEP, DELAY = 0.5, 0.3   # m from the way of the other one, s until the brakes act
MOST, TOO_MUCH = 2.0, 3.5  # m/s^2. Up to the second it brakes for somebody, as braking too little would stop us in his way. The first is for all else
GIVE_UP = 7.0            # m/s^2 that it would take, once we brake: to let go of the brakes there is worse than to stop a little late
SLOWEST = 1.5            # m/s
UNSEEN = 1.0             # s that somebody still counts after he was seen last, at a place that we do see. Hidden he counts until he must have passed
LONGEST = 10.0           # s, for that
VIEW_ERROR, LINE_ERROR = 1.0, 0.5  # m: only with both better than that it may creep. Nothing measures them yet
CREEP_STEP, CREEP_SPEED, GAINS, PAUSE = 0.5, 2 / 3.6, 0.5, 0.5  # m, m/s, m that a step has to show more, s to look before the next one
DONE = 12.0              # m behind the edge: through


class Answer(NamedTuple):
  state: str
  why: str = ""
  speed: float | None = None   # m/s, not more than that now
  accel: float | None = None   # m/s^2, not more than that
  wait: bool = False           # stand until the driver presses the accelerator
  need: float | None = None    # s of a gap that this turn takes
  seen: float | None = None    # s of it that we see if the traffic there drives at road_speed
  view: float | None = None    # m that we see to the side, the worse one of those that matter
  arrives: float | None = None  # s until he is there, for whom we wait, and from where he comes
  side: str | None = None
  extra: float = 0.0           # s that we can't see. Who is there within need + extra counts


def conflict(k, role, way, side):
  """(s until he is where we want to go, m from our bumper to his way, from where, s that he then takes to pass) or None.
  What only leaves, or goes the same way, is no matter"""
  over = HALF + k.length / 2  # m to the side, closer he is in front of us, also with his tail
  if abs(k.left) > abs(k.ahead) and abs(k.left) > SLOWEST and (k.y * k.left < 0.0 or abs(k.y) < over):
    comes = RIGHT if k.left > 0 else LEFT
    if role == STEM and way == RIGHT and comes == RIGHT:
      return None  # he stays on the other half of the road
    if k.x < 0.0:
      return None  # crosses behind our bumper
    return max(abs(k.y) - over, 0.0) / abs(k.left), k.x - 1.0, comes, 2 * over / abs(k.left)
  if role == THROUGH and way == side == LEFT and k.ahead < -SLOWEST and abs(k.ahead) > abs(k.left) and 0.0 < k.x < SEEN_FRONT and 0.5 < k.y < 9.0:
    return max(k.x - k.length / 2, 0.0) / -k.ahead, None, "ahead", k.length / -k.ahead
  return None


class TJunction:
  def __init__(self):
    self.reset()

  def reset(self):
    self.confirmed, self.stood, self.coming = False, False, {}
    self.braking = self.stopping = False  # for somebody right now, and: we braked for somebody at the edge, so we stop there even when he has passed
    self.step = None  # creeping: [m to the line when it began, m that we saw then, since when we stand again]

  def decide(self, CS, junction, way, around, now, control=None, lead=False, road_speed=50 / 3.6, sight=None,
             line=None, line_error=None, view_error=None) -> Answer:
    """20 times a second. way: LEFT, RIGHT, ON or None, from the route or the turn signal. around: Around, None when it is old. lead: we follow somebody.
    road_speed: m/s, the speed limit of the other road. sight: Sight, None: as far as the radars were seen to look. line: m to the edge of the road as
    the camera has it, line_error, view_error: m that this and the view may be wrong. None: not known, then it never creeps"""
    if junction is None or junction.role is None or junction.edge < -DONE:
      self.reset()
      return Answer(NONE, "no T junction")
    role, v, edge = junction.role, CS.vEgo, junction.edge
    need = NEED.get((role, way), NEED[(STEM, LEFT)] if role == STEM else None)  # way not known: as for the longer one
    view, extra = self.look(role, way, need, sight, road_speed, around is not None and around.corner)
    seen = None if need is None else need - extra
    told = {"need": need, "seen": seen, "view": view, "extra": extra}
    if control == LIGHT:
      self.reset()
      return Answer(NONE, "a traffic light, that is for the driving model and the driver", **told)

    # the driver says go: from now on nothing of this stops us in the way of somebody
    if CS.gasPressed and edge < NEAR:
      self.confirmed = True
    if CS.brakePressed:
      self.confirmed = False
    if self.confirmed:
      self.coming, self.braking, self.stopping = {}, False, False
      return Answer(GO, "the driver goes", **told)

    priority = role == THROUGH and way in (ON, None) and junction.other_lanes <= junction.own_lanes
    speed, why = self.limit(junction, way, control, v)
    blind = around is None or not around.corner
    worst = None if blind else self.worst(around, role, way, junction, now, None if need is None else need + extra, sight)

    if worst is not None and edge < NEAR and not priority:
      comes, its_way, side = worst[:3]
      # before the junction as the map has it, and before his way as the radar has it. Once the map says that we are in, only the radar counts
      room = min(edge if edge > 0.0 or its_way is None else math.inf, math.inf if its_way is None else its_way) - KEEP - v * DELAY
      asks = 0.0 if v < ROLLING else v * v / (2 * room) if room > 0.1 and edge > -ERROR - 2.0 else math.inf
      if asks > (GIVE_UP if self.braking else TOO_MUCH):
        self.braking = self.stopping = False
        return Answer(LATE, f"somebody from {side}, too late to stop before him", speed, **told, arrives=comes, side=side)
      self.stood |= v < ROLLING
      self.step, self.braking = None, True
      self.stopping |= edge < AT_EDGE
      return Answer(YIELD, f"somebody from {side} in {comes:.1f} s", speed, -min(asks * 1.1, TOO_MUCH) if asks else 0.0, v < ROLLING, **told,
                    arrives=comes, side=side)

    self.braking = False
    if v < ROLLING and -2.0 - ERROR < edge < AT_EDGE and not lead and not priority and (role == STEM or way == LEFT):
      self.stood = True
    if v > TURN_SPEED + 1.0:
      self.stood = False
    if self.stopping and not self.stood:
      room = edge - KEEP - v * DELAY
      asks = v * v / (2 * room) if room > 0.1 else math.inf
      if asks <= MOST:
        return Answer(HOLD, "he has passed, we stop to look", speed, -max(asks, 0.5), **told)
      self.stopping = False  # too near to the edge to stop before it
    if self.stood and not blind and worst is None and self.may_creep(v, now, view, extra, line, line_error, view_error):
      return Answer(CREEP, "half a metre to see more", CREEP_SPEED, **told)
    if self.stood:  # also after everybody has passed: that we see nobody does not mean that nobody comes
      return Answer(HOLD, "no radar, the driver looks" if blind else "nobody seen, the driver looks", speed, 0.0, True, **told)
    if speed is None:
      return Answer(PASS, why, **told)
    return Answer(LOOK if edge < AT_EDGE else SLOW, why, speed, **told)

  @staticmethod
  def look(role, way, need, sight, road_speed, alive):
    """(m that we see, s of the gap that we don't)"""
    if need is None:
      return None, 0.0
    if not alive:
      return 0.0, need
    if role == THROUGH:
      return SEEN_FRONT, compensation(SEEN_FRONT, SEEN_FRONT, road_speed, need)
    if sight is None:
      return SEEN, compensation(SEEN, SEEN, road_speed, need)
    views = [sight.get_view_limit(side) for side in ((LEFT,) if way == RIGHT else (LEFT, RIGHT))]
    return min(min(q.limit, q.clear) for q in views), max(compensation(q.limit, q.clear, road_speed, need) for q in views)

  def may_creep(self, v, now, view, extra, line, line_error, view_error):
    """Half a metre, look, and only on if that showed more"""
    if line is None or line_error is None or view_error is None or not (line_error < LINE_ERROR and view_error < VIEW_ERROR) or view is None:
      self.step = None
      return False
    if self.step is not None:
      begun, saw, stands = self.step
      if begun - line < CREEP_STEP - 0.05 and line > KEEP:
        return True
      if v >= ROLLING:
        return False
      if stands is None:
        self.step[2] = now
        return False
      if now - stands < PAUSE or view < saw + GAINS:
        return False
    if extra <= 0.0 or line - CREEP_STEP < KEEP:
      return False
    self.step = [line, view, None]
    return True

  def worst(self, around, role, way, junction, now, need, sight):
    """Who is there first within the gap that we need"""
    for k in around.vehicles:
      if not k.sure or not k.sources or weight(k) < COUNTS:
        continue
      found = conflict(k, role, way, junction.side)
      if found is not None:
        self.coming[k.number] = now, *found, k.y, k.left
      else:
        self.coming.pop(k.number, None)
    self.coming = {n: c for n, c in self.coming.items() if now - c[0] <= self.kept(c, now, sight)}
    left = [(max(c[1] - (now - c[0]), 0.0), c[2], c[3]) for c in self.coming.values()]
    return min((c for c in left if c[0] < (need or 3.0)), key=lambda c: c[0], default=None)

  @staticmethod
  def kept(c, now, sight):
    """s that he counts after he was seen last"""
    seen, comes, its_way, _, passes, y, left = c
    if sight is not None and its_way is not None:
      y += left * (now - seen)
      view = sight.get_view_limit(LEFT if y > 0 else RIGHT, its_way + 1.0)
      if abs(y) < view.limit:
        return UNSEEN  # he would be at a place that we see, and he is not there
    return min(max(comes + passes, UNSEEN), LONGEST)

  @staticmethod
  def limit(junction, way, control, v):
    """(m/s now, why) so that we are slow enough at the edge. None: as it is"""
    if junction.role == THROUGH and way in (ON, None):
      if junction.other_lanes > junction.own_lanes:
        target, why = TURN_SPEED, "the other road has more lanes"
      elif junction.own_half <= ALLEY:
        target, why = ALLEY_SPEED, "a side road in a narrow street"
      else:
        return None, "our road goes on"
    elif control == STOP:
      target, why = 0.0, "a stop sign"
    elif control == GIVE_WAY:
      target, why = GIVE_WAY_SPEED, "a sign to give way"
    else:
      target, why = TURN_SPEED, "our road ends" if junction.role == STEM else "a turn"
    return math.sqrt(target ** 2 + 2 * EASE * max(junction.edge - ERROR, 0.0)), why
