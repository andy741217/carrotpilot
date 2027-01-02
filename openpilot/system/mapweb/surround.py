"""The eight directions around us: for each how well it is seen and what is going on there. In the shadow like overtake_shadow.py, for /replay only.

Both are always told together, and apart from each other: "nothing reported" where little is seen is not "nothing there". Out of the same steps come the moments
that are worth a second look beyond overtaking (Moments): a queue in the lane beside us, somebody who may run into us from behind, a large one that comes too
near, the one ahead of the one ahead braking, the one ahead leaving and showing something slow, somebody merging.

What is not here because the data do not tell: doors that open, and which lane beyond a barrier that we do not see belongs to what road.
"""
import math

from openpilot.system.mapweb import overtake_shadow as S

AHEAD_LEFT, AHEAD, AHEAD_RIGHT, LEFT, RIGHT, BACK_LEFT, BACK, BACK_RIGHT = range(8)
GOOD, PART, NONE = 2, 1, 0
LANE_OF = {AHEAD_LEFT: 1, AHEAD: 3, AHEAD_RIGHT: 2, LEFT: 1, RIGHT: 2, BACK_LEFT: 1, BACK: 3, BACK_RIGHT: 2}  # of overtake_shadow.LANES
RANGE = {AHEAD_LEFT: (5.0, 60.0), AHEAD: (5.0, 60.0), AHEAD_RIGHT: (5.0, 60.0), LEFT: (-10.0, 5.0), RIGHT: (-10.0, 5.0),
         BACK_LEFT: (-60.0, -10.0), BACK: (-60.0, -10.0), BACK_RIGHT: (-60.0, -10.0)}  # m that the quality is for
SOME, MOST = 0.2, 0.6    # share of it that is unknown

HALF_LANE = 1.5          # m from the middle of our lane
SIDE = 1.9, 5.2          # m, the lane beside ours
QUEUE = 2, 90.0, 30 / 3.6, 50 / 3.6  # vehicles, m ahead, m/s that we are faster, and our least speed
APART = 1.5, 3           # m from the middle of our lane to the other one's: so many standing reports in between are a barrier. The number, smoothed
RUNS_INTO = 3.0, 3.0, 40.0  # m/s^2 that it has to brake, m/s that it is faster, m: somebody behind us
TIGHT = 0.6              # m between a large one and our side
LONG = 7.0               # m from which on one is large whatever the camera says
BRAKES = -1.5, 0.6       # m/s^2, and s of it
SLOW_THERE = 5.0, 5.0, 4.0  # m/s slower than we are, s until we are there, s after the one ahead has begun to leave
MERGES = 2.2, 0.5, 3.0, 8.0  # m to the side that it begins from, m/s to the side, s, m along: in our lane beside us or right before us by then
NEAR_TIME = 5.0          # s until one is here, less is told


def large(k) -> bool:
  return k.kind == 1 or 2 * k.half > LONG


def ahead_in_lane(cars):
  return sorted((k for k in cars if k.sure and abs(k.y) < HALF_LANE and k.x - k.half > 0.0), key=lambda k: k.x)


def brakes_for(k) -> float:
  """m/s^2 that one behind us has to brake not to touch us"""
  return max(k.v, 0.0) ** 2 / (2 * max(k.gap(), 0.5))


class Surround:
  def __init__(self):
    self.between = {1: 0.0, -1: 0.0}  # side -> how many standing reports there are between our lane and the next one

  def barrier(self, still, moved):
    """Something that stands between the lanes: that queue is on another road"""
    for side in (1, -1):
      n = sum(1 for x, y in zip(still[::2], still[1::2], strict=True)
              if 50 < x < 600 and APART[0] < side * (y / 10 + moved) < S.WIDTH - 0.6)
      self.between[side] += 0.1 * (n - self.between[side])

  def queue(self, cars, v_ego, side):
    """(how fast they go, how many, the nearest) when the lane beside us stands or crawls while we drive fast, or None"""
    there = [k for k in cars if k.sure and SIDE[0] < k.y * side < SIDE[1] and 0.0 < k.x < QUEUE[1] and k.v + v_ego > -1.0]
    if len(there) < QUEUE[0] or v_ego < QUEUE[3]:
      return None
    speeds = sorted(k.v + v_ego for k in there)
    middle = speeds[len(speeds) // 2] if len(speeds) % 2 else (speeds[len(speeds) // 2 - 1] + speeds[len(speeds) // 2]) / 2
    return (middle, len(there), min(there, key=lambda k: k.x)) if v_ego - middle > QUEUE[2] else None

  def look(self, out, v_ego, front, corner, still):
    """out: of Shadow.step. Returns for each of the eight [how well it is seen, why not better, what is there, number or None, a value or None]"""
    cars = [k for k in out["cars"] if k.sure]
    self.barrier(still, out["moved"])
    eight = []
    for where in range(8):
      a, b = RANGE[where]
      row = out["view"][LANE_OF[where]][int((a - S.BACK) // S.CELL):int((b - S.BACK) // S.CELL)]
      unknown = row.count(S.UNKNOWN) / len(row)
      seen = GOOD if unknown < SOME else PART if unknown < MOST else NONE
      why = ""
      if seen != GOOD:
        y = S.LANES[LANE_OF[where]]
        gone = [q for q in out["lost"] if a - 5.0 < q[0] < b + 5.0 and abs(q[1] - y) < S.WIDTH / 2]
        if not (corner or (front and where in (AHEAD_LEFT, AHEAD, AHEAD_RIGHT))):
          why = "off"
        elif gone:
          why = "lost nearing" if any(q[2] * (-1 if q[0] > 0 else 1) > 1.0 for q in gone) else "lost"
        else:
          cells = [a + (i + 0.5) * S.CELL for i, s in enumerate(row) if s == S.UNKNOWN]
          beyond = sum(math.hypot(x - S.MIDDLE, y) >= S.reach(x, y, front, corner) for x in cells)
          why = "far" if beyond * 2 > len(cells) else "hidden"
      eight.append([seen, why, *self.what(where, cars, v_ego)])
    return eight

  def what(self, where, cars, v_ego):
    """(what is there, number, value)"""
    def soonest(there):
      near = [(k.arrives(), k) for k in there if k.arrives() < NEAR_TIME]  # nan is not less
      return min(near, key=lambda q: q[0]) if near else None
    if where == AHEAD:
      line = ahead_in_lane(cars)
      if len(line) > 1 and line[1].accel < BRAKES[0]:
        return "next brakes", line[1].number, round(line[1].accel, 1)
      if line and line[0].accel < BRAKES[0]:
        return "brakes", line[0].number, round(line[0].accel, 1)
      hit = soonest(line[:1])
      return ("nears", hit[1].number, round(hit[0], 1)) if hit else ("", None, None)
    if where == BACK:
      behind = [k for k in cars if abs(k.y) < HALF_LANE and k.x < -2.0]
      near = max(behind, key=lambda k: k.x, default=None)
      if near is None:
        return "", None, None
      if near.v > RUNS_INTO[1] and near.gap() < RUNS_INTO[2] and brakes_for(near) > RUNS_INTO[0]:
        return "runs into", near.number, round(near.arrives(), 1)
      hit = soonest([near])
      return ("nears", near.number, round(hit[0], 1)) if hit else ("", None, None)
    side = 1 if where in (AHEAD_LEFT, LEFT, BACK_LEFT) else -1
    lane = [k for k in cars if SIDE[0] - 0.4 < k.y * side < SIDE[1]]
    if where in (LEFT, RIGHT):
      beside = [k for k in lane if k.x + k.half > -S.OURS[0] and k.x - k.half < 0.0 and k.v + v_ego > 1.5]
      tight = next((k for k in beside if large(k) and abs(k.y) - max(k.side, 1.25) - S.OURS[1] < TIGHT), None)
      if tight is not None:
        return "tight", tight.number, round(max(abs(tight.y) - max(tight.side, 1.25) - S.OURS[1], 0.0), 1)
      one = min(beside, key=lambda k: abs(k.y), default=None)
      return ("scooter" if one.kind == 3 else "beside", one.number, None) if one else ("", None, None)
    if where in (AHEAD_LEFT, AHEAD_RIGHT):
      comes = next((k for k in lane if k.x > 0.0 and k.v + v_ego > 3.0 and merges(k)), None)  # not one that comes towards us
      if comes is not None:
        return "merges", comes.number, None
      queue = self.queue(cars, v_ego, side)
      if queue is not None:
        return "queue apart" if self.between[side] > APART[1] else "queue", queue[2].number, round(queue[0] * 3.6)
      return "", None, None
    hit = soonest([k for k in lane if k.x < -2.0])
    return ("scooter nears" if hit[1].kind == 3 else "nears", hit[1].number, round(hit[0], 1)) if hit else ("", None, None)


def merges(k) -> bool:
  """Comes over from the side and will be where we are, or right before us"""
  if abs(k.y) < MERGES[0] or abs(k.vy) < MERGES[1] or k.y * k.vy > 0.0:
    return False
  return any(abs(k.at(t)[1]) < HALF_LANE and -S.OURS[0] < k.at(t)[0] < MERGES[3] for t in (1.0, 1.5, 2.0, 2.5, MERGES[2]))


class Moments:
  """(why, number) of what begins in this step. Each has to hold for a while"""
  HOLD = {"queue": 2.0, "next brakes": BRAKES[1], "runs into": 0.4, "tight": 1.0, "merges": 0.4}

  def __init__(self):
    self.since, self.said = {}, set()
    self.lead = self.left = None  # the one right ahead, and (s, number) of one that has begun to leave our lane
    self.begun = 0.0  # since when it is that one

  def look(self, t, v_ego, cars, eight, bend, own) -> list[tuple[str, int | None]]:
    """own: we ourselves go to another lane. bend: 1/m"""
    now = {(what, number) for _, _, what, number, _ in eight if what in self.HOLD}
    if abs(bend) > 1 / 200 or own:  # the lanes are somewhere else
      now = {q for q in now if q[0] == "runs into" and abs(bend) < 1 / 50}
    queue = next((q for q in now if q[0] == "queue"), None)
    if queue is not None:  # the nearest of a queue is another one all the time
      now = {q for q in now if q[0] != "queue"} | {("queue", None)}
    self.since = {q: self.since.get(q, t) for q in now}
    out = [q for q, begun in self.since.items() if t - begun >= self.HOLD[q[0]] - 1e-6 and q not in self.said]
    self.said = {q for q in self.said if q in now} | set(out)
    out += self.shows(t, v_ego, cars, own or abs(bend) > 1 / 200)
    return out

  def shows(self, t, v_ego, cars, blind):
    """The one ahead leaves our lane, and there is somebody slow or something that stands"""
    line = ahead_in_lane(cars)
    here = {k.number: k for k in cars if k.sure}
    if blind:
      self.lead = self.left = None
      return []
    gone = here.get(self.lead) if self.lead is not None else None
    if gone is not None and abs(gone.y) > HALF_LANE and gone.x > 0.0:
      if t - self.begun > 1.0:  # not one that was there only because the road was estimated wrongly for a moment
        self.left = t, self.lead
      self.lead = None
    if line and abs(line[0].y) < 1.2 and line[0].v + v_ego > 2.0 and line[0].number != self.lead:  # not one that comes towards us
      self.lead, self.begun = line[0].number, t
    if self.left is None:
      return []
    if t - self.left[0] > SLOW_THERE[2]:
      self.left = None
      return []
    slow = next((k for k in line[:1] if k.number != self.left[1] and -k.v > SLOW_THERE[0] and k.gap() / -k.v < SLOW_THERE[1]), None)
    if slow is None:
      return []
    self.left = None
    return [("shows", slow.number)]
