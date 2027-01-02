"""What a lane change to the left would meet, and what we cannot know about it. In the shadow: it is written down and shown after the drive, see
overtake_recorder.py, /replay on the phone and tools/ev6/overtake_report.py. Nothing that drives reads it, and it sends nothing.

Three questions, each answered for itself:
- is there a reason to overtake (wanted)
- do we meet somebody on the way: every vehicle and we ourselves as boxes that move on for some seconds (meet)
- what do we see: every 5 m of the lanes beside us is OCCUPIED, FREE or UNKNOWN (view)

FREE needs a reason: the radars report, they have been seen to reach that far in that direction, nothing stands in between, and nobody was lost there. Even then
it only means that nothing was reported: a motorcycle may be missed. All else is UNKNOWN. The best that the whole can say is that it foresees no conflict.
"""
import math

from openpilot.selfdrive.car.moving import turn_rate
from openpilot.sunnypilot.selfdrive.controls.lib.lane_gap import LaneGap
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import needed

UNKNOWN, FREE, OCCUPIED = 0, 1, 2
LANES = 7.0, 3.5, -3.5, 0.0  # m to the left of our lane's middle: the third lane, the left one, the right one, our own
LEFT = 1                 # of these, the one that we would go to
WIDTH = 3.5              # m
CELL, BACK, AHEAD = 5.0, -100.0, 100.0  # m
CELLS = int((AHEAD - BACK) / CELL)

OURS = 4.68, 0.95        # m, our length and half our width
HALVES = {0: 0.95, 1: 1.25, 2: 0.95, 3: 0.45}  # half the width of a vehicle, by its kind
# How far the corner radars reported moving vehicles, every 10 degrees from straight behind over the right side, ahead and the left side: 95 % of the reports of
# three minutes in town (2027-01-01) were nearer. 0: nobody has driven there yet, so nothing is known. No data of the maker, and no data for motorcycles
REACH = (89.6, 61.0, 61.8, 51.3, 74.3, 72.0, 46.7, 0, 0, 0, 0, 0, 0, 48.6, 46.8, 70.3, 67.3, 88.7,
         88.7, 67.3, 70.3, 46.8, 48.6, 56.3, 56.1, 32.0, 31.7, 32.0, 32.7, 46.7, 72.0, 74.3, 51.3, 61.8, 61.0, 89.6)
TRUST = 0.9              # of that: on the motorway one turned up at 86 m, where it would have been free (2027-01-01)
SETTLED = 1.0            # s that the corner radars report until a place can be free: they need up to that for somebody new
FRONT_REACH = 150.0, 10.0  # m, and degrees to both sides of straight ahead: the front radar
MIDDLE = -2.3            # m, from where these were measured
CORNERS = ((-0.3, 0.8), (-0.3, -0.8)), ((-4.3, 0.8), (-4.3, -0.8))  # about where the radars sit: at the front, at the back

GONE = 6.0               # s that we don't know what became of a vehicle that was lost
FOUND = 6.0, 1.5         # m along and to the side: a new one that near to it is the same
LOST_ROOM = 4.0, 3.0     # m along, and per s since then: where it may be by now

TAKES = 5.0              # s from the first move to the middle of the other lane
AFTER = 2.0              # s that we look on
STEP = 0.25              # s
SIGNAL = 4.0             # s that the lamp is on before we move, as in auto_overtake.py
OFF = 0.5, 0.35, 6.0     # m, m/s^2, m: how far off along the road the prediction may be, growing with the time and at most (film of 2027-01-01: 9 of 10 were
#                          within 0.6, 1.7 and 3.2 m after 1, 2 and 3 s)
OFF_SIDE = 0.3           # m
EASE = 1.0               # m/s^2 with which we would slow down behind the car ahead in that lane, as in lane_gap.py to begin
SIDEWAYS = 0.4           # m/s, less is no change of lanes
TREND = 1.5, 3.0         # s that somebody goes on speeding up or braking, and m/s^2 that we believe
DRIVES = 5.0             # m/s, slower things are the roadside
HIDDEN = 40 / 3.6        # m/s that somebody whom we cannot see may be faster
BESIDE = -15.0, 10.0     # m: there nothing may be unknown

SLOWER, SLOWER_BY, HOLDS_UP = 0.10, 10 / 3.6, 4.0  # when the car ahead holds us up, as in overtake_hint.py
MIN_SPEED = 60 / 3.6     # m/s
MOST_BEND = 1 / 500      # 1/m, in a sharper bend the lanes behind us are somewhere else

CLEAR, CLOSE, CONFLICT, BLIND = "clear", "close", "conflict", "blind"


def reach(x, y, front, corner) -> float:
  """m from MIDDLE up to where the radars have been seen to see somebody in that direction"""
  angle = math.degrees(math.atan2(y, x - MIDDLE))
  far = float(REACH[int((angle + 180.0) // 10) % 36]) if corner else 0.0
  return TRUST * max(far, FRONT_REACH[0]) if front and abs(angle) < FRONT_REACH[1] else TRUST * far


class Car:
  """One of allAround, straightened along our road"""
  __slots__ = ("accel", "half", "kind", "last", "number", "seen", "side", "sources", "sure", "v", "vy", "x", "y")

  def __init__(self, k, v_ego, bend, moved):
    self.number, self.x, self.kind = k.number, k.x, k.kind
    self.y = k.y - bend * k.x ** 2 / 2 + moved
    self.v = k.ahead - v_ego
    self.vy = k.left - bend * k.x * k.ahead  # the road turns away from our axis, and everybody on it with it
    self.accel, self.half, self.side = k.accel, max(k.length, 2.0) / 2, HALVES.get(k.kind, 0.95)
    self.sources, self.seen, self.sure = k.sources, bool(k.sources), bool(k.sure)
    self.last = 0.0  # s since somebody saw it

  def at(self, t):
    """(m ahead, m to the left) in t s"""
    push = min(max(self.accel, -TREND[1]), TREND[1])
    held = min(t, TREND[0])
    x = self.x + self.v * t + push * (held * t - held ** 2 / 2)
    over = self.vy * t if abs(self.vy) > SIDEWAYS else 0.0
    return x, self.y + min(max(over, -WIDTH), WIDTH)

  def gap(self) -> float:
    """m between its bumper and ours, 0 when it is beside us"""
    return max(-(self.x + self.half) - OURS[0], self.x - self.half, 0.0)

  def arrives(self) -> float:
    """s until it is beside us when nobody changes his speed, nan: it does not come nearer"""
    closing = self.v if self.x < 0.0 else -self.v
    return self.gap() / closing if closing > 0.5 and self.gap() > 0.0 else math.nan


def way(t, delay, moved) -> float:
  """m to the left that we are in t s, when we begin after delay s. moved: that we are already"""
  left = max(WIDTH - moved, 0.0)
  share = min(max((t - delay) / max(TAKES * left / WIDTH, 0.5), 0.0), 1.0)
  return moved + left * share * share * (3.0 - 2.0 * share)


def meet(cars, v_ego, delay, moved):
  """Whom we would meet: (CONFLICT or CLOSE, s from now, car), or None. Our front comes in first and our tail leaves last, so both lanes count"""
  close, inside = None, None
  n = int((delay + TAKES + AFTER) / STEP)
  for i in range(n + 1):
    t = i * STEP
    ours = way(t, delay, moved)
    if ours <= moved + 0.05:
      continue
    if ours > WIDTH / 2 and inside is None:
      inside = t
    off = min(OFF[0] + OFF[1] * t * t, OFF[2])
    for k in cars:
      x, y = k.at(t)
      if abs(y - ours) > OURS[1] + k.side + OFF_SIDE:
        continue
      since = None if k.x < 0.0 or k.v >= 0.0 else 0.0 if k.y < WIDTH / 2 else inside
      if since is not None:  # behind it we slow down until we are no faster: the one in our lane from now on, one in the other lane once we are there
        held = min(t - since, -k.v / EASE)
        x += EASE * (held * (t - since) - held ** 2 / 2)
      if x - k.half - off < 0.0 and x + k.half + off > -OURS[0]:
        return CONFLICT, t, k
      back = -(x + k.half) - OURS[0]
      if close is None and back > 0.0 and ours > WIDTH / 2 and back < needed(k.v, v_ego):
        close = CLOSE, t, k
  return close


class Shadow:
  def __init__(self):
    self.t, self.cars, self.surround = None, (), None
    self.back = None  # the number under which one that was lost has just been found again
    self.seen_at = {}
    self.known, self.lost = {}, []  # number -> Car in the last step. [s, m ahead, m to the left, m/s faster] of those that are gone
    self.gap = LaneGap()
    self.since = None  # since when the corner radars report
    self.before, self.moved, self.lit = None, 0.0, None

  def place(self, line, signal, now):
    """How far we have moved to the left since the lamp was lit. The line jumps by a lane when we cross it, so only small steps are added up"""
    if not signal:
      self.before, self.moved, self.lit = line, 0.0, None
      return
    self.lit = now if self.lit is None else self.lit
    if line is not None and self.before is not None and -0.3 < self.before - line < 0.7:
      self.moved = min(max(self.moved + self.before - line, 0.0), WIDTH)
    self.before = line

  def lose(self, cars, dt, now):
    here = {k.number for k in cars}
    self.lost = [[t, x + v * dt, y, v] for t, x, y, v in self.lost if now - t < GONE]
    for number, k in self.known.items():
      if number not in here and k.sure and abs(k.x) < AHEAD and -2 * WIDTH < k.y < 3 * WIDTH:
        self.lost.append([now, k.x + k.v * dt, k.y, k.v])
    self.back, lost = None, []
    for q in self.lost:
      found = next((k for k in cars if abs(k.x - q[1]) < FOUND[0] + LOST_ROOM[1] * (now - q[0]) and abs(k.y - q[2]) < FOUND[1]), None)
      if found is None and BACK < q[1] < AHEAD:
        lost.append(q)
      elif found is not None and found.number not in self.known:
        self.back = found.number
    self.lost = lost
    self.known = {k.number: k for k in cars}

  def view(self, cars, front, corner, bend, now):
    """For each of LANES a list of CELLS states, from BACK to AHEAD"""
    out = []
    for lane in LANES:
      row = []
      for i in range(CELLS):
        x = BACK + (i + 0.5) * CELL
        y = lane - self.moved
        state = UNKNOWN
        if math.hypot(x - MIDDLE, y) < reach(x, y, front, corner) and (abs(bend) < MOST_BEND or abs(x) < 40.0):
          if any(not self.behind(c, x, y, cars) for c in CORNERS[x < MIDDLE]):
            state = FREE
        row.append(state)
      for t, x, y, _ in self.lost:
        if abs(y - lane) < WIDTH / 2 + 0.5:
          room = LOST_ROOM[0] + LOST_ROOM[1] * (now - t)
          self.fill(row, x - room, x + room, UNKNOWN)
      for k in cars:
        if abs(k.y - lane) < WIDTH / 2 + k.side - 0.4 and (k.seen or k.sure):
          self.fill(row, k.x - k.half, k.x + k.half, OCCUPIED if k.seen and k.sure else UNKNOWN)
      out.append(row)
    return out

  def behind(self, corner, x, y, cars) -> bool:
    """Does somebody stand between that corner of ours and the place"""
    cx, cy = corner
    far, angle = math.hypot(x - cx, y - cy), math.atan2(y - cy, x - cx)
    for k in cars:
      ky = k.y - self.moved
      dx, dy = k.x - cx, ky - cy
      near = math.hypot(dx, dy)
      if not k.seen or near < 1.0 or far < near + k.half:
        continue
      half = math.atan2(abs(dy) / near * k.half + abs(dx) / near * k.side, near)
      if abs(math.remainder(angle - math.atan2(dy, dx), 2 * math.pi)) < half:
        return True
    return False

  @staticmethod
  def fill(row, a, b, state):
    for i in range(max(int((a - BACK) // CELL), 0), min(int((b - BACK) // CELL), CELLS - 1) + 1):
      row[i] = state

  def sight(self, row) -> float:
    """m behind our rear bumper up to where the left lane is known. inf: somebody we see drives there, the lane behind him does not matter"""
    for i in range(int((-OURS[0] - BACK) // CELL), -1, -1):
      if row[i] == OCCUPIED:
        return math.inf
      if row[i] == UNKNOWN:
        return max(-(BACK + (i + 1) * CELL) - OURS[0], 0.0)
    return -BACK - OURS[0]

  def step(self, now, v_ego, steering_deg, vehicles, front, corner, lead=None, set_speed=0.0, signal=False, line=None, age=0.0):
    """One look, five times a second. vehicles: of allAround, age s old. lead: (m ahead, m/s) or None. signal: our left lamp. line: m from our middle to
    the line on our left, or None. Returns what is written down"""
    dt = 0.0 if self.t is None else now - self.t
    if not 0.0 <= dt < 1.0:
      self.__init__()
      dt = 0.0
    self.t = now
    self.place(line, signal, now)
    fresh = 0.0 <= age < 0.3
    front, corner = front and fresh, corner and fresh
    bend = turn_rate(v_ego, steering_deg) / max(v_ego, 1.0) if self.moved < 0.3 else 0.0  # while we change lanes the wheel does not tell how the road runs
    cars = [Car(k, v_ego, bend, self.moved) for k in vehicles if fresh and math.isfinite(k.x + k.y + k.ahead + k.left)]
    for k in cars:
      if k.seen:
        self.seen_at[k.number] = now
      k.last = now - self.seen_at.setdefault(k.number, now)
    everybody = cars
    self.seen_at = {k.number: self.seen_at[k.number] for k in cars}
    cars = [k for k in cars if k.v + v_ego > DRIVES]
    self.lose(cars, dt, now)
    self.since = None if not corner else now if self.since is None else self.since
    settled = corner and now - self.since >= SETTLED
    view = self.view(cars if v_ego > MIN_SPEED else everybody, front and settled, settled, bend, now)
    row = view[LEFT]
    sight = self.sight(row) if corner else 0.0

    self.gap.update(vehicles if fresh else (), v_ego, steering_deg, self.moved, now)
    lead_speed = lead[1] if lead else 0.0
    begun = self.moved > 0.3
    now_rule = "no radar" if not corner else self.gap.problem(v_ego, lead_speed, not begun, now)

    sure = [k for k in cars if k.sure]
    delay = 0.0 if begun else max(SIGNAL - (now - self.lit), 0.0) if self.lit is not None else SIGNAL
    hit = meet(sure, v_ego, delay, self.moved)
    beside = row[int((BESIDE[0] - BACK) // CELL):int((BESIDE[1] - BACK) // CELL)]
    blind = []
    if not corner:
      blind.append("radar")
    elif abs(bend) > MOST_BEND:
      blind.append("bend")
    else:
      if UNKNOWN in beside:
        blind.append("beside")
      if sight < needed(HIDDEN, v_ego):
        blind.append("behind")
    verdict = hit[0] if hit else BLIND if blind else CLEAR
    later = None
    if hit and not begun:
      # one from behind has to be past us before we move at all: that he goes on as fast as now is only a guess
      later = next((n for n in range(1, 11) if not meet(sure, v_ego, delay + n, self.moved) and
                    (hit[2].x > 0.0 or hit[2].v <= 0.0 or hit[2].at(delay + n)[0] > hit[2].half)), None)
    who = hit[2] if hit else min((k for k in sure if abs(k.y - WIDTH) < WIDTH / 2 and k.x < 0.0), key=lambda k: -k.x, default=None)
    flow = [k.v + v_ego for k in sure if abs(k.y - WIDTH) < WIDTH / 2 and 0.0 < k.x < AHEAD]
    wanted = bool(lead and v_ego > MIN_SPEED and lead[0] < HOLDS_UP * v_ego and lead[1] <= set_speed * (1 - SLOWER) and lead[1] <= set_speed - SLOWER_BY)
    return {"wanted": wanted, "verdict": verdict, "when": hit[1] if hit else None, "later": later, "blind": blind, "rule": now_rule,
            "sight": sight, "flow": sum(flow) / len(flow) if flow else None, "moved": self.moved, "view": view, "cars": everybody, "back": self.back,
            "lost": [q[1:] for q in self.lost],
            "who": None if who is None else (who.number, who.gap(), who.v, who.arrives(), who.x > 0.0)}
