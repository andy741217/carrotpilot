"""What stands beside the road, for the vision page: guard rails as lines, and single things. Out of the standing reports of all radars (allAround.still).

The radars see a rail only ahead of us, and only its posts, one every 4 m. So each report puts weight on a cell of a grid (0.5 m) that lies on the road
while we drive over it: what was seen ahead is still known beside and behind us. On a motorway (2 minutes of 2027-01-01) something was known right beside
us in 90 % of the time, and in 3 % without that memory.

Display only, and no more than that may hang on it: the radars don't tell how high something is, so a sign above the road looks like something in our lane.
That is why something single is shown there only once we are so near that the beam passes below a sign. And what no radar reports is not shown either: an
empty place is not a free one.
Lines only from SHOWN on. In town what stands beside the road are parked cars, poles and pillars with the mouths of alleys between them: joined to a line they
would close a way that is open (checked against the film of 2027-01-01 09:51). So below that only single things are shown, and the parked cars have their own
list (traffic.py).
"""
import math

CELL = 0.5             # m
SHOWN, HIDDEN = 50 / 3.6, 42 / 3.6  # m/s, from there on things are joined to rails
ONE = 1.5              # m, in town: what is that near to each other is one thing
NEED, SINGLE, MOST = 1.5, 3.5, 6.0  # weight from which on a cell counts, the same for a single thing, and the most it gets
WEIGHT, FAR = (1.0, 0.35), 80.0     # of a report close by and at FAR, m
SPREAD = 0.006         # m to the side per m of distance, how sure the radar is
MEMORY = 12.0          # s
BACK, AHEAD = -45.0, 90.0  # m that the page gets
KEEP = -60.0
POSTS = 13.0, 1.0      # m along and across between two posts of one rail: not every one shines
SHORTEST = 6.0         # m, less is no rail
OUR_LANE = 2.4         # m to the side: what is single in there may be a sign above the road
ON_ROAD, NOW = 22.0, 0.3  # m ahead: a sign is out of the beam long before (at 37 and 27 m on the film of 2027-01-01), so what is still reported that
#                           near, within that many s, stands on the road, whatever it is
NEAR, GONE = (10.0, 30.0, 1.5), 0.5  # what stands right ahead is reported all the time. s without, and it was above the road
VEHICLES = 3.5, 1.8    # m around a vehicle that are its own
EVERY = 0.2            # s
FROM_AXLE = 3.75       # m from our rear axle to the front bumper
EVEN = 0.15            # m that a line may be off when points are left out


def straighten(line, off=EVEN):
  """Without the points that hardly change it"""
  if len(line) < 3:
    return line
  (x0, y0), (x1, y1) = line[0], line[-1]
  long = math.hypot(x1 - x0, y1 - y0) or 1e-6
  worst, at = max((abs((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)) / long, i) for i, (x, y) in enumerate(line))
  return [line[0], line[-1]] if worst < off else straighten(line[:at + 1], off)[:-1] + straighten(line[at:], off)


class Standing:
  def __init__(self):
    self.reset()

  def reset(self):
    self.cells = {}   # (i, j) -> [weight, last seen, sum of x, sum of y, times]
    self.driven = {}  # cell -> when somebody else drove there. What is reported there afterwards is above the road, or has just fallen down
    self.x = self.y = self.heading = 0.0  # our rear axle
    self.t = self.stamp = None
    self.begun = getattr(self, "begun", 0) + 1  # another ground: what was laid on the old one is gone
    self.shown, self.made, self.id, self.out = False, -math.inf, 0, ([], [])
    self.rails = []  # the same lines as places (x, y) of the grid, for seen_road.py

  def move(self, v, turn, now):
    """We drive on. After a gap everything begins anew"""
    dt = 0.0 if self.t is None else now - self.t
    if not 0.0 <= dt < 0.5:
      self.reset()
      dt = 0.0
    self.t = now
    middle = self.heading + turn * dt / 2
    self.x, self.y, self.heading = self.x + v * dt * math.cos(middle), self.y + v * dt * math.sin(middle), self.heading + turn * dt

  def place(self, x, y):
    """From m ahead of our front bumper and to the left"""
    x, c, s = x + FROM_AXLE, math.cos(self.heading), math.sin(self.heading)
    return self.x + x * c - y * s, self.y + x * s + y * c

  def at(self) -> list[float]:
    """Where we are on the ground, for the page"""
    return [round(self.x, 2), round(self.y, 2), round(self.heading, 4)]

  def ours(self, a, b):
    dx, dy, c, s = a - self.x, b - self.y, math.cos(self.heading), math.sin(self.heading)
    return dx * c + dy * s - FROM_AXLE, dy * c - dx * s

  def update(self, around, stamp, v, turn, now, beyond=None):
    """around: allAround, or None. stamp: its time. turn: rad/s. beyond: moves points out of the roads that are drawn, see OwnRoad.beyond().
    Returns what the page gets, or None"""
    self.move(v, turn, now)
    self.shown = v > (HIDDEN if self.shown else SHOWN)
    if around is not None and stamp != self.stamp:
      self.stamp = stamp
      late = min(max(now - stamp, 0.0), 0.3)
      still = list(around.still)
      for x, y in zip(still[::2], still[1::2], strict=True):
        self.report(x / 10 - v * late, y / 10, now)
      for k in around.vehicles:
        if k.sure and k.sources and math.hypot(k.ahead, k.left) > 5.0:
          self.drives(k.x, k.y, k.length, now)
    if now - self.made >= EVERY:
      self.made, self.id = now, self.id + 1
      self.tidy(now)
      self.out = self.shapes([(k.x, k.y) for k in around.vehicles] if around is not None else [], beyond, now, v)
    lines, things = self.out
    self.rails = [list(zip(line[::2], line[1::2], strict=True)) for line in lines]
    return {"id": self.id, "rails": lines, "things": things}

  def report(self, x, y, now):
    w = WEIGHT[0] + (WEIGHT[1] - WEIGHT[0]) * min(max(x, 0.0) / FAR, 1.0)
    for dy, share in ((0.0, 1.0),) if SPREAD * x < CELL / 2 else ((0.0, 0.6), (-CELL, 0.4), (CELL, 0.4)):
      a, b = self.place(x, y + dy)
      cell = self.cells.setdefault((math.floor(a / CELL), math.floor(b / CELL)), [0.0, now, 0.0, 0.0, 0])
      cell[0], cell[1] = min(cell[0] + w * share, MOST), now
      a, b = self.place(x, y)
      cell[2], cell[3], cell[4] = cell[2] + a, cell[3] + b, cell[4] + 1

  def drives(self, x, y, length, now):
    for i in range(int(length / CELL) + 1):
      for dy in (-0.7, -0.2, 0.3, 0.8):
        a, b = self.place(x - length / 2 + i * CELL, y + dy)
        key = math.floor(a / CELL), math.floor(b / CELL)
        self.cells.pop(key, None)
        self.driven[key] = now

  def tidy(self, now):
    keep = {}
    for key, cell in self.cells.items():
      x, y = self.ours((key[0] + 0.5) * CELL, (key[1] + 0.5) * CELL)
      above = NEAR[0] < x < NEAR[1] and abs(y) < NEAR[2] and now - cell[1] > GONE
      if now - cell[1] < MEMORY and x > KEEP and not above and not (-FROM_AXLE - 1.0 < x < 0.0 and abs(y) < 1.0):
        keep[key] = cell
    self.cells = keep
    self.driven = {key: t for key, t in self.driven.items() if now - t < MEMORY}

  def shapes(self, vehicles, beyond, now, v):
    """(rails, single things), on the grid's own ground. A rail: [x, y, x, y, ...], from behind us to ahead"""
    posts = []
    for key, cell in self.cells.items():
      if cell[0] >= NEED and key not in self.driven:
        x, y = self.ours(cell[2] / cell[4], cell[3] / cell[4])
        if BACK < x < AHEAD:
          posts.append([x, y, cell[0], cell[1]])
    posts.sort()
    rails = []  # of each the posts so far
    if not self.shown:
      for post in posts:
        one = next((rail for rail in reversed(rails) if math.dist(rail[0][:2], post[:2]) < ONE), None)
        if one is None:
          rails.append([post])
        else:
          one.append(post)
      posts = []
    for post in posts:
      best = None
      for rail in reversed(rails):
        x, y, *_ = rail[-1]
        if post[0] - x > POSTS[0]:
          continue
        ys = [q[1] for q in rail[-4:]]
        gap = abs(post[1] - sum(ys) / len(ys))
        if gap < POSTS[1] and (best is None or gap < best[0]):
          best = gap, rail
      if best is None:
        rails.append([post])
      else:
        best[1].append(post)
    lines, things = [], []
    for rail in rails:
      if self.shown and rail[-1][0] - rail[0][0] >= SHORTEST and len(rail) > 2:
        line = self.even(rail)
        if beyond is not None:
          line = beyond(line)
        if len(line) > 1:
          lines.append([round(q, 1) for x, y in straighten(line) for q in self.place(x, y)])
      else:
        weight = sum(q[2] for q in rail)
        x, y = (sum(q[i] * q[2] for q in rail) / weight for i in (0, 1))
        late = now - max(q[3] for q in rail)
        on_road = late < NOW and x + v * late < ON_ROAD  # where it was when it was last reported
        taken = any(abs(x - a) < VEHICLES[0] and abs(y - b) < VEHICLES[1] for a, b in vehicles)
        if max(q[2] for q in rail) >= SINGLE and (abs(y) > OUR_LANE or on_road) and not taken:
          spot = beyond([(x, y)]) if beyond is not None and abs(y) > OUR_LANE else [(x, y)]
          things += [[round(q, 1) for q in self.place(*spot[0])]] if spot else []
    return lines, things

  @staticmethod
  def even(rail):
    """Its middle every 2 m, smooth"""
    line = []
    for x, y, w, _ in rail:
      if line and x - line[-1][0] / line[-1][2] < 2.0:
        q = line[-1]
        q[0], q[1], q[2] = q[0] + x * w, q[1] + y * w, q[2] + w
      else:
        line.append([x * w, y * w, w])
    line = [(a / w, b / w) for a, b, w in line]
    out = []
    for i, (x, _) in enumerate(line):
      near = line[max(i - 2, 0):i + 3]
      n, mx, my = len(near), sum(q[0] for q in near) / len(near), sum(q[1] for q in near) / len(near)
      spread = sum((q[0] - mx) ** 2 for q in near)
      slope = sum((q[0] - mx) * (q[1] - my) for q in near) / spread if n > 2 and spread > 1.0 else 0.0
      out.append((x, my + slope * (x - mx)))
    return out
