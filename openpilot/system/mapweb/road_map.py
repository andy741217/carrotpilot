"""The road on the page, from the offline map alone: the lines painted on it, our lane, and where the road goes on ahead of us.

The map says how many lanes a road has and whether it is one way, but not how it is painted: the lines are where they usually are. The driving model
draws nothing here. Only which part of a lane we are in is measured, by the car's camera or the model, because GPS is some metres wrong.
"""
import math

import numpy as np

DASHED, EDGE, MIDDLE, SMALL, YELLOW, DOUBLE, HIDDEN = 0, 1, 2, 3, 4, 5, 9  # white dashes, a white line, double yellow, yellow
# dashes, a yellow line, double white. HIDDEN: at the side of a small road, drawn when the car sees a line there
RADIUS = 170.0       # m around the place where the roads were gathered
STEP = 3.0           # m between the places that are looked at
DASH, PERIOD = 4.0, 10.0  # m: white dashes in Taiwan, and from one to the next, as the page draws them
SHORTEST = 6.0       # m of line between two junctions
MOTORWAY = 2         # up to this class roads cross on bridges
MAJOR = 9            # up to this class roads have a line at the side, and end the lines of those that they cross
CROSSING = 0.87      # cos: a road that runs less than some 30 degrees across goes on with ours
AHEAD, BESIDE = 90.0, 15.0  # m
JOINT = 5.0          # m between the ends of two roads that belong together. Each is drawn 1.5 m too long
LONGER = 1.5         # m that each road runs past its ends, see OVERLAP in map_tiles.py
BEND = 0.5           # cos: up to 60 degrees between two roads that go on in each other
CUT = 1.5            # m that a rounded road may leave the map in a bend. Sharper bends stay as they are
NO_MIDDLE = 5.0      # m from edge to edge: a road that is less wide has no line in its middle
ONE, TWO, THREE = 6.0, 7.5, 9.5  # m of one direction: less than the first is one lane, from the second on two, from the third on three
HALVES = 25.0        # m between the middles of the two halves of a road
NARROW = 2.6         # m between two lines that have no lane between them
COUNT_OTHER = 1.0    # s on another road until its lanes are counted
COUNT_TIME, COUNT_LEAST, COUNT_SURE = 6.0, 2.0, 0.7  # s that what is seen of the lanes counts, s of it at least, and which part has to agree
BORROW = 24.0        # m of the road that comes next, which shape the end of a line
PACE = 3.0           # m between the places of the way ahead
IN_LANE, OFF_LANE = 0.5, 0.9  # m from the middle of a lane: how far we may be without lines that tell it, and at most with them
HOLD_TIME = 0.25     # s until we are back in our lanes
LANE_TIME, ROAD_TIME, EDGE_TIME = 0.6, 1.5, 2.0  # s
FARTHEST = 14.0      # m that GPS may be beside the road
LOOK, TIGHTEST = 6.0, 6.0  # m: how far ahead the wheel looks on the drawn way, and the smallest bend that a car can drive
RAIL, RAIL_MOVES = 0.4, 4.5  # m beside the edge of the road that a guard rail stands at the least, and m that it may be moved there
KERB = 1.0           # m from the middle of a vehicle to the edge of the road
VEHICLE = 2.3        # m from the end of a vehicle that the radar sees to its middle
WIDE = 7.4           # m to each side on the plain road that is drawn without a map
LAMP_GAP = 35.0      # m between street lamps, which stand LAMP_ASIDE m beside the road, on both sides of wide ones
LAMP_ASIDE, WIDE_ROAD, MAX_LAMPS = 0.9, 6.0, 160
PARTED = 0.9         # m between the yellow lines of the two directions, where each has two lanes or more
ISLAND = 1.0         # m between two halves of a road, from when on they have a median between them that shows
MEDIAN, DIVIDED = 4.6, 30.0  # m: two halves of a road whose lanes are nearer than the first meet at a double yellow line, up to the second they have a median
WRONG_WAY = 8.0      # m that a road where a vehicle would drive against the traffic counts as further away
BORDER, DASHES, SIDE = 4.0, 2.0, 1.0  # m: what counts against a lane that does not fit to how the lines are painted, see painted()
EDGE_WEIGHT = 1.7    # what a m between the edge of the road that is seen and the one in the map counts
MISFIT = 5.0         # m: what a vehicle beside us without a lane counts against a place on the road


def drive(line) -> list[tuple[float, float]]:
  """What a car drives that follows the places of `line`, 1 m apart, from (0, 0) on and pointing forward: one place per m"""
  x = y = heading = 0.0
  places, out, j = [(float(a), float(b)) for a, b in line], [(0.0, 0.0)], 0
  for _ in range(int(AHEAD)):
    while j < len(places) - 1 and math.hypot(places[j][0] - x, places[j][1] - y) < LOOK:
      j += 1
    dx, dy = places[j][0] - x, places[j][1] - y
    far = math.hypot(dx, dy)
    off = math.atan2(dy, dx) - heading
    if j == len(places) - 1 and (far < 1.0 or math.cos(off) < 0):
      break
    bend = 2 * math.sin(off) / max(far, LOOK) if math.cos(off) > 0 else math.copysign(1.0, math.sin(off))
    heading += min(max(bend, -1 / TIGHTEST), 1 / TIGHTEST)
    x, y = x + math.cos(heading), y + math.sin(heading)
    out.append((x, y))
  return out


def direction(points) -> np.ndarray:
  """Unit vectors along a line, one per point"""
  way = np.gradient(points, axis=0) if len(points) > 1 else np.array([[1.0, 0.0]])
  return way / np.maximum(np.hypot(way[:, 0], way[:, 1]), 1e-6)[:, None]


def spread(points, step) -> np.ndarray:
  s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
  at = np.linspace(0.0, s[-1], max(round(s[-1] / step), 1) + 1)
  return np.column_stack((np.interp(at, s, points[:, 0]), np.interp(at, s, points[:, 1])))


def rounded_corners(points, reach) -> np.ndarray:
  """Even points with their corners rounded over `reach` points to each side. What is straight stays straight"""
  if len(points) < 3:
    return points
  first, last = points[0] - points[1], points[-1] - points[-2]
  more = np.arange(reach, 0, -1)[:, None]
  long = np.vstack((points[0] + first * more, points, points[-1] + last * more[::-1]))
  kernel = np.bartlett(2 * reach + 3)[1:-1]
  return np.column_stack([np.convolve(long[:, k], kernel / kernel.sum(), "valid") for k in (0, 1)])


def parted(count, one_way) -> float:
  """m between the two directions of a road with two lanes or more each"""
  return PARTED if count >= 4 and not one_way else 0.0


def lines_across(count, kind, one_way, lane) -> list[tuple[int, float]]:
  """[(what it looks like, m to the left of the middle)] of a road. One of 4 m has no line but those at its sides"""
  gap = parted(count, one_way) / 2
  half = count * lane / 2
  # traffic keeps to the right: of three lanes two go our way
  middle = None if one_way or count < 2 else (count + 1) // 2
  out = []
  for i in range(1, count):
    at = -half + i * lane
    if i != middle:
      out.append((DASHED, at + (0.0 if middle is None else gap if i > middle else -gap)))
    elif gap:
      out += [(YELLOW, at - gap), (YELLOW, at + gap)]
    else:
      out.append((MIDDLE if kind and kind <= MAJOR else SMALL, at))
  return out + [(EDGE, half + gap), (EDGE, -half - gap)]


LOOKS = {("dashed", False): DASHED, ("dashed", True): SMALL,
         ("solid", False): EDGE, ("solid", True): YELLOW, ("double", False): DOUBLE, ("double", True): MIDDLE}


def repaint(look, seen) -> int:
  """What a line of the map looks like where the car sees one. Only the line towards the oncoming traffic follows the car: between lanes that go the same way
  there are always dashes, and at the side always a solid white line. That line is yellow, the car often calls it white"""
  kind, _ = seen
  if look not in (MIDDLE, SMALL) or seen == ("dashed", False):
    return look
  return LOOKS[kind, True]


def opposite(points, way, left, starts, ways, long, which, widths) -> np.ndarray:
  """m to the left of each point to the middle of the nearest half of the road that runs the other way, inf without one. widths: both halves' lanes"""
  out = np.full(len(points), np.inf)
  if which.any():
    s, w, n = starts[which], ways[which] / long[which][:, None], long[which]
    away = points[:, None] - s[None]
    along = (away * w[None]).sum(axis=2)
    beside = -(away * left[:, None]).sum(axis=2)  # of its start, to our left
    beside += along * (w[None] * left[:, None]).sum(axis=2)
    beside[(way @ w.T > -0.94) | (along < -2.0) | (along > n + 2.0) | (beside < 1.0)] = np.inf
    out = beside.min(axis=1)
    known = np.isfinite(out)
    if known.any():  # even, so that the line is
      even = np.convolve(np.pad(np.interp(np.arange(len(out)), np.flatnonzero(known), out[known]), 4, "edge"), np.full(9, 1 / 9), "valid")
      out = np.where(known, even, np.inf)
  return out


def strands(roads) -> list[tuple[np.ndarray, int, list[int], float, float]]:
  """The map cuts a road into many pieces. Drawn one by one, their lines have a step wherever two of them meet, so they are put together again:
  [(places, the piece that says what it looks like, all its pieces, from where to where along the places it is this road)]"""
  pieces, nodes, out = [], [], []
  for a, b in roads.spans:
    piece = roads.center[a:b].copy()
    pieces.append(piece)
    for end, before in ((0, 1), (-1, -2)):
      way = piece[end] - piece[before]
      way = way / max(math.hypot(*way), 1e-6)
      nodes.append(piece[end] - way * LONGER)
      out.append(way)
  nodes, out = np.array(nodes), np.array(out)
  # the end of a road is number 2 * road + (0 at its start, 1 at its end)
  turn = -(out @ out.T)
  close = (np.abs(nodes[:, None] - nodes[None]) < 1.0).all(axis=2) & (turn > BEND)

  def alike(i, j):
    (count, kind, one_way), (count2, kind2, one_way2) = roads.kinds[i], roads.kinds[j]
    return count == count2 and one_way == one_way2 and (1 <= kind <= MOTORWAY) == (1 <= kind2 <= MOTORWAY) and (1 <= kind <= MAJOR) == (1 <= kind2 <= MAJOR)

  pairs = []
  for e, f in zip(*np.nonzero(np.triu(close, 1)), strict=True):
    i, j = int(e) // 2, int(f) // 2
    if i == j or roads.kinds[i][2] != roads.kinds[j][2] or (roads.kinds[i][2] and e % 2 == f % 2):  # one way roads go on forward only
      continue
    pairs.append((float(turn[e, f]) + 0.2 * alike(i, j), int(e), int(f)))
  after = {}
  for _, e, f in sorted(pairs, reverse=True):
    if e not in after and f not in after:
      after[e], after[f] = f, e

  def places(e):
    """The piece whose end e is, from there on, without what it is too long"""
    piece = pieces[e // 2].copy()
    for end in (0, 1):
      if e // 2 * 2 + end in after:
        piece[-end] = nodes[e // 2 * 2 + end]
    return piece[::-1] if e % 2 else piece

  done, result = set(), []
  for i in range(len(pieces)):
    if i in done:
      continue
    first = 2 * i  # back to where this road begins
    while first in after and alike(after[first] // 2, i) and after[first] // 2 != i:
      first = after[first] ^ 1
      if first // 2 == i:  # a ring
        break
    if first % 2 and roads.kinds[i][2]:
      first = 2 * i
    line, members, end = [], [], first
    while True:
      line.append(places(end) if not line else places(end)[1:])
      members.append(end // 2)
      done.add(end // 2)
      last = end ^ 1
      if last not in after or not alike(after[last] // 2, i) or after[last] // 2 in done:
        break
      end = after[last]
    line = np.vstack(line)
    size, begin = float(np.hypot(*np.diff(line, axis=0).T).sum()), 0.0
    more = [None, None]
    for k, e in enumerate((first, last)):
      if e in after and after[e] // 2 not in members:
        piece = places(after[e])
        s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(piece, axis=0).T))))
        at = np.append(s[(s > 0) & (s < BORROW)], min(BORROW, s[-1]))
        more[k] = np.column_stack((np.interp(at, s, piece[:, 0]), np.interp(at, s, piece[:, 1])))
        if k == 0:
          begin = float(at[-1])
    line = np.vstack([p for p in (more[0][::-1] if more[0] is not None else None, line, more[1]) if p is not None])
    result.append((line, i, members, begin, begin + size))
  return result


def evenly(line, begin, end) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Even places along one of the strands() with its bends rounded, how far along each is, and which are on the road itself"""
  even = spread(line, STEP)
  along = np.linspace(0.0, float(np.hypot(*np.diff(line, axis=0).T).sum()), len(even))
  return rounded_corners(even, 6), along, (along > begin - STEP) & (along < end + STEP)


def surfaces(roads, edges) -> list[tuple[np.ndarray, np.ndarray]]:
  """The left and the right edge of the roads as they are drawn: gentle bends are round like the lines on them, `edges` has all the others"""
  out, edges = [], list(edges)
  for i, (a, b) in enumerate(roads.spans):
    if roads.kinds and roads.kinds[i][2]:  # wider halves reach over to each other, see close_medians in map_tiles.py
      off = edges[i][0] - roads.center[a:b]
      far, half = np.hypot(*off.T), roads.half[a:b]
      island = far > half + ISLAND / 2 + 0.45
      edges[i] = np.where(island[:, None], roads.center[a:b] + off * (half / np.maximum(far, 1e-6))[:, None], edges[i][0]), edges[i][1]
  for line, _, members, begin, end in strands(roads):
    points, along, mine = evenly(line, begin, end)
    off = np.hypot(*(points - spread(line, STEP)).T).max()
    if len(points) < 3 or not 0.02 < off < CUT:
      out += [edges[i] for i in members]
      continue
    way = direction(points)
    left = np.column_stack((-way[:, 1], way[:, 0]))
    # how wide it is at the places of the map
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(line, axis=0).T))))
    at, wide = [], []
    for i in members:
      a, b = roads.spans[i]
      center = roads.center[a:b]
      near = np.argmin(np.hypot(*(center[:, None] - line[None]).transpose(2, 0, 1)), axis=1)
      at.append(s[near])
      wide.append(np.column_stack([np.hypot(*(edge - center).T) for edge in edges[i]]))
    at, wide = np.concatenate(at), np.vstack(wide)
    order = np.argsort(at, kind="stable")
    to_left, to_right = (np.interp(along, at[order], wide[order, k])[:, None] for k in (0, 1))
    out.append(((points + left * to_left)[mine], (points - left * to_right)[mine]))
  return out


def markings(roads, lane) -> list[list]:
  """[[what it looks like, x, y, x, y, ...]] in the frame of the roads. No line runs through a junction"""
  out = []
  if not roads.kinds:
    return out
  starts, ways, halves, owner = [], [], [], []
  for i, (a, b) in enumerate(roads.spans):
    starts.append(roads.center[a:b - 1])
    ways.append(np.diff(roads.center[a:b], axis=0))
    halves.append(roads.half[a:b - 1])
    owner.append(np.full(b - a - 1, i))
  starts, ways, halves, owner = np.vstack(starts), np.vstack(ways), np.concatenate(halves), np.concatenate(owner)
  long = np.maximum(np.hypot(ways[:, 0], ways[:, 1]), 1e-6)
  kinds = np.array([kind for _, kind, _ in roads.kinds])[owner]
  for line, i, members, begin, end in strands(roads):
    count, kind, one_way = roads.kinds[i]
    wanted = lines_across(count, kind, one_way, lane)
    points, _, mine = evenly(line, begin, end)
    near = (np.hypot(points[:, 0], points[:, 1]) < RADIUS) & mine
    if not wanted or not near.any():
      continue
    way = direction(points)
    left = np.column_stack((-way[:, 1], way[:, 0]))
    low, high = points.min(axis=0) - 25, points.max(axis=0) + 25
    ends = starts + ways
    foreign = ~np.isin(owner, members)
    others = foreign & (np.maximum(starts, ends) > low).all(axis=1) & (np.minimum(starts, ends) < high).all(axis=1)
    if 1 <= kind <= MOTORWAY:
      others[:] = False
    else:
      others &= ~((kinds >= 1) & (kinds <= MOTORWAY))
    s, w, h, n, small = starts[others], ways[others], halves[others], long[others], (kinds[others] == 0) | (kinds[others] > MAJOR)
    crossing = np.abs(way @ (w / n[:, None]).T) < CROSSING
    lines = [(look, points + left * at, near) for look, at in wanted]
    if one_way and 1 <= kind <= MAJOR:
      # We drive on the right, so what comes towards us is on the left: a double yellow line where both halves meet, one yellow line at a median
      half = count * lane / 2
      apart = opposite(points, way, left, starts, ways, long, np.array([o and 1 <= k <= MAJOR for _, k, o in roads.kinds])[owner] & foreign,
                       np.array([c for c, _, _ in roads.kinds])[owner] * lane / 2 + half)
      close = apart < half * 2 + (0.0 if kind <= MOTORWAY else MEDIAN)  # a motorway always has a barrier
      meet, divided = close, ~close & (apart < half * 2 + DIVIDED)
      lines = [(look, line, near & ~meet & ~divided) if at == half else (look, line, near) for (look, at), (_, line, _) in zip(wanted, lines, strict=True)]
      # each half has its own yellow line, and where they are near there is PARTED between the two
      aside = np.where(meet, np.where(meet, apart, 0.0) / 2 - PARTED / 2, half)
      lines.append((YELLOW, points + left * aside[:, None], near & (meet | divided)))
    for look, line, shown in lines:
      free = shown
      if len(s):
        away = line[:, None] - s[None]
        t = np.clip((away * w).sum(axis=2) / n ** 2, 0.0, 1.0)
        inside = np.hypot(*(away - t[..., None] * w).transpose(2, 0, 1)) < h - 0.2
        # a lane into a yard or a small street opens only the line at the side of a big road
        counts = crossing if look in (EDGE, YELLOW, HIDDEN) or not 1 <= kind <= MAJOR else crossing & ~small
        free = shown & ~(inside & counts).any(axis=1)
      runs = np.flatnonzero(free)
      for run in np.split(runs, np.flatnonzero(np.diff(runs) > 1) + 1):
        if len(run) * STEP >= SHORTEST:
          straight = (way[run] @ way[run[0]]).min() > 0.9998  # 1 degree
          keep = np.unique(np.append(run[::2], run[-1])) if straight else run
          out.append([look, *(round(float(v), 2) for v in line[keep].ravel())])
  return out


def keep_dashes(marks, move, old) -> list[list]:
  """`marks` with their dashes where the ones of `old` are, so that nothing jumps when the roads are gathered again. move: from the frame of old to ours"""
  before = []
  for look, *line in old:
    if look in (DASHED, SMALL):
      p = np.array(line).reshape(-1, 2) + move
      before.append((p, np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))))
  out = []
  for look, *line in marks:
    if look in (DASHED, SMALL) and before:
      p = np.array(line).reshape(-1, 2)
      s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))
      order = np.argsort(np.hypot(*p.T))[:3]  # nearest to us
      for v in order.tolist():
        found = None
        for q, t in before:
          w = np.diff(q, axis=0)
          size = np.maximum((w ** 2).sum(axis=1), 1e-9)
          u = np.clip(((p[v] - q[:-1]) * w).sum(axis=1) / size, 0.0, 1.0)
          away = np.hypot(*(q[:-1] + w * u[:, None] - p[v]).T)
          j = int(np.argmin(away))
          if away[j] < 0.4:
            ahead = p[min(v + 1, len(p) - 1)] - p[max(v - 1, 0)]
            place = t[j] + u[j] * math.sqrt(size[j])
            found = place if ahead @ w[j] > 0 else DASH - place
            break
        if found is not None:
          cut = (s[v] - found) % PERIOD
          if 0.05 < cut < PERIOD - 0.05 and s[-1] - cut > SHORTEST:
            keep = s > cut
            start = np.array([np.interp(cut, s, p[:, k]) for k in (0, 1)])
            line = np.round(np.vstack((start, p[keep])), 2).ravel().tolist()
          break
    out.append([look, *line])
  return out


def street_lamps(roads, edges) -> list[list[float]]:
  """[[x, y, x and y of the direction towards the road]]. The map knows none: they stand at even places, and at the same ones when the roads are
  gathered again further on. None stands on another road"""
  if not roads.spans:
    return []
  k = math.radians(1) * 6378137.0
  origin = np.array([math.fmod(roads.lon * k * math.cos(math.radians(round(roads.lat))), LAMP_GAP), math.fmod(roads.lat * k, LAMP_GAP)])
  out, owner = [], []
  for i, ((a, b), both) in enumerate(zip(roads.spans, edges, strict=True)):
    center = roads.center[a:b]
    if b - a < 2:
      continue
    size = np.abs(center[-1] - center[0])
    axis = int(size[1] > size[0])
    for side, edge in enumerate(both):  # left, right
      if side == 0 and (roads.kinds[i][2] or roads.half[a] < WIDE_ROAD):  # between two halves of a road stands none
        continue
      along = center[:, axis] + origin[axis] + side * LAMP_GAP / 2
      last = np.full(2, 1e9)
      for j in np.flatnonzero(np.floor(along[1:] / LAMP_GAP) != np.floor(along[:-1] / LAMP_GAP)):
        step = along[j + 1] - along[j]
        t = (max(math.floor(along[j] / LAMP_GAP), math.floor(along[j + 1] / LAMP_GAP)) * LAMP_GAP - along[j]) / step
        c, e = center[j] + (center[j + 1] - center[j]) * t, edge[j] + (edge[j + 1] - edge[j]) * t
        inward = (c - e) / max(math.hypot(*(c - e)), 1e-6)
        p = e - inward * LAMP_ASIDE
        if math.hypot(*(p - last)) > LAMP_GAP / 2:
          out.append([*p, *inward])
          owner.append(i)
          last = p
  if not out:
    return []
  index = np.concatenate([np.arange(a, b - 1) for a, b in roads.spans])
  road = np.concatenate([np.full(b - a - 1, i) for i, (a, b) in enumerate(roads.spans)])
  start, w = roads.center[index], roads.center[index + 1] - roads.center[index]
  long2, half = np.maximum((w ** 2).sum(axis=1), 1e-9), roads.half[index]
  kept = []
  for i, lamp in sorted(zip(owner, out, strict=True), key=lambda x: math.hypot(*x[1][:2])):
    v = np.array(lamp[:2]) - start
    t = np.clip((v * w).sum(axis=1) / long2, 0.0, 1.0)
    if not np.any((road != i) & (np.hypot(*(v - w * t[:, None]).T) < half + 0.4)):
      kept.append([round(float(lamp[0]), 1), round(float(lamp[1]), 1), round(float(lamp[2]), 2), round(float(lamp[3]), 2)])
    if len(kept) == MAX_LAMPS:
      break
  return kept


def recount(roads, pieces, count, half_width):
  """The same roads with `count` lanes on some of their pieces. Where a road runs stays as the map has it"""
  left, right, half, kinds = roads.left.copy(), roads.right.copy(), roads.half.copy(), list(roads.kinds)
  for i in pieces:
    a, b = roads.spans[i]
    before, kind, one_way = kinds[i]
    new = half[a:b] + half_width(count, kind, one_way) - half_width(before, kind, one_way)
    grow = (new / half[a:b])[:, None]
    center = roads.center[a:b]
    off = left[a:b] - center
    far = np.hypot(off[:, 0], off[:, 1])[:, None]
    # one half of a road may reach over to the other one, see close_medians in map_tiles.py
    left[a:b] = center + np.where(one_way & (far > half[a:b, None] * 1.2), off * np.maximum(1.0, new[:, None] / far), off * grow)
    right[a:b] = center + (right[a:b] - center) * grow
    half[a:b], kinds[i] = new, (count, kind, one_way)
  return roads._replace(left=left, right=right, half=half, kinds=kinds)


class LaneCount:
  """How many lanes our road has, from what the car sees of it: the map often does not know. It holds as long as the map says the same of the road"""
  def __init__(self, lane, half_width):
    self.lane, self.half_width = lane, half_width  # half_width: (lanes, class, one way) -> m, as the map is drawn
    self.road, self.votes, self.count = None, {}, None
    self.base, self.pieces, self.made = None, [], None
    self.other = 0.0

  def look(self, lines, edges, paint, outer, one_way) -> int | None:
    """lines, edges, outer: m to the left of us of the lines beside us, of the edges of the road and of the next lines further out, None when not sure.
    None: it cannot be told. How wide the road is says it: 4 m have no line in the middle, 6 m one lane each way, 8 m in one direction are two lanes with a
    shoulder, 10 m three. In between the lines say it"""
    if edges[1] is None:
      return None
    whole = None if edges[0] is None else edges[0] - edges[1]
    if not one_way and whole is not None and 2.5 < whole < NO_MIDDLE and lines == [None, None]:
      return 1
    if None in lines or not 2.4 < lines[0] - lines[1] < 4.4:
      return None
    beside = []
    for line, edge, out, look in zip(lines, edges, outer, paint, strict=True):
      away = abs(out - line) if out is not None else 0.0
      if 1.0 < away < NARROW:  # a strip that is too narrow for a car, for scooters or parking, is no lane
        line, away = out, 0.0
      room = 0 if edge is None else int((abs(edge - line) + 0.1) / 3.1)
      if room == 1 and away < NARROW:  # as wide as a lane, but nothing divides it: a lane begins at dashes, a shoulder at a solid line
        room = int(look is not None and look[0] == "dashed")
      beside.append(room)
    if one_way:
      return None if whole is None else self.wide(whole, 1 + sum(beside))
    if paint[0] is None:
      return None
    middle = lines[0]
    if paint[0] == ("dashed", False) and whole is not None and whole > 13.0 and edges[0] - middle > 9.0:  # there is another lane that goes our way
      middle += self.lane
      beside[1] += 1
    return 2 * self.wide(middle - edges[1], 1 + beside[1])

  @staticmethod
  def wide(width, lines) -> int:
    """Lanes in one direction that is so many m wide. lines: how many there are by the lines"""
    return 3 if width >= THREE else 2 if width >= TWO else 1 if width < ONE else min(lines, 2)

  def other_half(self, roads, own, ours) -> list[int]:
    """The pieces of the other direction of our road: it is as wide as ours"""
    def lay(i):
      a, b = roads.spans[i]
      return roads.center[a:b], direction(roads.center[a:b])
    out = []
    points, ways = (np.vstack(v) for v in zip(*(lay(i) for i in ours), strict=True))
    for i, kinds in enumerate(roads.kinds):
      if i in ours or kinds != roads.kinds[own]:
        continue
      p, w = lay(i)
      away = p[:, None] - points[None]
      left = away[..., 1] * ways[None, :, 0] - away[..., 0] * ways[None, :, 1]
      close = (np.hypot(away[..., 0], away[..., 1]) < HALVES) & (left > 0) & (w @ ways.T < -0.9)
      if close.any(axis=1).mean() > 0.5:
        out.append(i)
    return out

  def update(self, roads, own, seen, dt):
    """The roads with the lanes that are seen. own: the piece we are on. seen: (lines, edges, paint, outer) for look(), or None"""
    if roads is not self.base:
      self.base, self.made = roads, None
      self.strands = [s[2] for s in strands(roads)] if roads.spans else []
    if own is None or own >= len(roads.kinds):
      return self.made or roads
    if roads.kinds[own] != self.road:
      self.other += dt
      if self.road is not None and self.other < COUNT_OTHER:  # at a junction the other road is the nearest one for a moment
        return self.made or roads
      self.road, self.votes, self.count = roads.kinds[own], {}, None
    self.other = 0.0
    look = self.look(*seen, self.road[2]) if seen is not None else None
    if look is not None and 1 <= self.road[1] <= MOTORWAY:
      look = None  # the map knows them
    if look is not None and look >= (3 if self.road[2] else 6) and self.road[0] > look:
      look = self.road[0]
    if look is not None:
      self.votes = {n: v * math.exp(-dt / COUNT_TIME) for n, v in self.votes.items()}
      self.votes[look] = self.votes.get(look, 0.0) + dt
      best = max(self.votes, key=self.votes.get)
      if self.votes[best] > COUNT_SURE * max(sum(self.votes.values()), COUNT_LEAST):
        self.count = best
    pieces = next((s for s in self.strands if own in s), [own])
    if self.road[2]:
      pieces = pieces + self.other_half(roads, own, pieces)
    want = self.count if self.count not in (None, self.road[0]) else None
    if self.made is None or (want, pieces) != self.pieces:
      self.pieces = want, pieces
      self.made = roads if want is None else recount(roads, pieces, want, self.half_width)
    return self.made


class OwnRoad:
  """Which road we are on, how far the map has to move sideways, and the way ahead"""
  def __init__(self, lane, bumper):
    self.lane, self.bumper = lane, bumper  # m: the width of a lane, from the GPS position to the front bumper
    self.shift, self.edge = 0.0, None
    self.seen = None  # (lanes of our road, one way, we drive against its direction on the map, m from its middle to our lane)
    self.held = False     # whether we have been on a road, and so stay in its lanes
    self.settled = False  # not while the map still moves over to the right lane
    self.roads, self.own, self.spot, self.marks = None, None, None, None

  @staticmethod
  def nearest(center, spans, kinds):
    """(road, m to its left where we are, whether it runs against us) of the nearest road along our way, which is never the half of the oncoming traffic
    while there is another. center: forward, left"""
    def cost(i, y, against):
      return abs(y) + (100.0 if against and kinds and kinds[i][2] else 0.0)
    best = None
    for i, (a, b) in enumerate(spans):
      p = center[a:b]
      for j in np.flatnonzero((p[:-1, 0] <= 0) != (p[1:, 0] <= 0)):
        (d0, y0), (d1, y1) = p[j], p[j + 1]
        if abs(d1 - d0) < 0.93 * math.hypot(d1 - d0, y1 - y0):  # more than about 20 degrees off
          continue
        y = float(y0 + (y1 - y0) * -d0 / (d1 - d0))
        if best is None or cost(i, y, d1 < d0) < cost(*best):
          best = i, y, bool(d1 < d0)
    return best

  @staticmethod
  def ours(count, one_way, against) -> int:
    """How many lanes go our way, from the right on. Of three lanes two go the way of the map"""
    return count if one_way else count // 2 if against else (count + 1) // 2

  def lanes(self, count, ours, one_way) -> list[float]:
    """m from the middle of the road to the middle of each lane that goes our way, to our left"""
    return [(k + 0.5 - count / 2) * self.lane - parted(count, one_way) / 2 for k in range(ours)]

  @staticmethod
  def painted(k, ours, paint) -> float:
    """What the lines beside us say against the lane k, from the right: yellow or double to our left is the oncoming traffic, white dashes are not.
    At the right a solid line is mostly the last one, but before a junction every line is solid"""
    left, right = paint
    out = 0.0
    if left is not None:
      if (left[1] or left[0] == "double") and k != ours - 1:
        out += BORDER
      elif left == ("dashed", False) and k == ours - 1:
        out += DASHES
    if right is not None and (right[0] == "dashed") == (k == 0):
      out += SIDE
    return out

  def beside(self, marks) -> list:
    """The place in `marks` of the line at our left and right, None without one"""
    out = [None, None]
    if self.spot is None or not marks:
      return out
    if marks is not self.marks:
      self.marks = marks
      self.dots = np.concatenate([np.array(m[1:]).reshape(-1, 2) for m in marks])
      self.dot_of = np.concatenate([np.full(len(m) // 2, i) for i, m in enumerate(marks)])
      self.look_of = np.concatenate([np.full(len(m) // 2, m[0]) for m in marks])
    (x, y), (s, c), at, most = self.spot
    away = self.dots - (x, y)
    along, aside = away @ (s, c), away @ (-c, s)
    near = np.abs(along) < 8.0
    for i, side in enumerate((1, -1)):
      off = np.abs(aside - at - side * self.lane / 2)
      if side == 1 and most:  # both halves of a road may leave some room between them
        off = np.where(np.isin(self.look_of, (MIDDLE, YELLOW)) & (aside > at) & (off < MEDIAN), 0.5, off)
      off = np.where(near, off, np.inf)
      j = int(np.argmin(off))
      if off[j] < 0.9:
        out[i] = int(self.dot_of[j])
    return out

  def misfits(self, at, count, ours, beside) -> int:
    """How many vehicles beside us would have no lane that goes their way if ours were the one `at` m to the left of the middle"""
    half, middle = (count * self.lane + parted(count, False)) / 2, (ours - count / 2) * self.lane
    return sum(at + lat < middle if oncoming else not -half < at + lat < middle for lat, oncoming in beside)

  def place(self, vehicles) -> list[tuple[float, float]]:
    """[(d, lat)] of vehicles (d, lat, oncoming, angle), the same ones moved onto the road, oncoming ones onto
    their half"""
    if self.roads is None or not len(self.center):
      return [(d, min(max(lat, -WIDE), WIDE)) for d, lat, *_ in vehicles]
    p, w = self.start, self.along_
    out = []
    for d, lat, oncoming, angle in vehicles:
      at = np.array([d + VEHICLE + self.bumper, lat])
      t = np.clip(((at - p) * w).sum(axis=1) / self.long2, 0.0, 1.0)
      foot = p + w * t[:, None]
      off = at - foot
      side_ = (w[:, 0] * off[:, 1] - w[:, 1] * off[:, 0]) / self.long  # m to the left of the road's middle, as the map has it
      low, high = -np.maximum(self.room, 0.0), np.maximum(np.where(self.single, self.lanes_ - KERB, self.room), 0.0)
      goes = (w[:, 0] * math.cos(angle) + w[:, 1] * math.sin(angle)) / self.long * (-1 if oncoming else 1)  # 1: the way of the map, -1: against it
      wrong = self.single & (goes < -0.7)
      if oncoming:  # in his own half, never in ours
        low = np.where(~self.single & (goes < -0.7), np.minimum(self.middle + KERB, high), low)
        high = np.where(~self.single & (goes > 0.7), np.maximum(self.middle - KERB, low), high)
      put = np.clip(side_, low, high)
      target = foot + np.column_stack((-w[:, 1], w[:, 0])) * (put / self.long)[:, None]
      gap = np.hypot(*(at - target).T)
      over = np.where(np.abs(side_ - put) < 1e-6, np.maximum(gap - 1.0, 0.0), gap)  # at a bend there is a little room between two pieces
      k = int(np.argmin(over + WRONG_WAY * wrong))
      if over[k] > 0:
        x, y = target[k]
        out.append((float(x) - VEHICLE - self.bumper, float(y)))
      else:
        out.append((d, lat))
    return out

  def beyond(self, line) -> list[tuple[float, float]]:
    """Points (d, lat) of what stands beside the road. One that would stand on the road as it is drawn goes to its edge, and is left out far inside"""
    if self.roads is None or not len(self.center):
      return line
    p, w, out = self.start, self.along_, []
    alike = np.abs(w[:, 0]) > 0.8 * self.long  # no road that crosses ours
    for d, lat in line:
      at = np.array([d + self.bumper, lat])
      t = ((at - p) * w).sum(axis=1) / self.long2
      off = at - p
      side = (w[:, 0] * off[:, 1] - w[:, 1] * off[:, 0]) / self.long
      edge = self.room + KERB + RAIL
      inside = np.where(alike & (t >= 0.0) & (t <= 1.0), edge - np.abs(side), -1.0)
      k = int(np.argmax(inside)) if len(inside) else 0
      if not len(inside) or inside[k] <= 0:
        out.append((d, lat))
      elif inside[k] < RAIL_MOVES:
        x, y = at + np.array([-w[k, 1], w[k, 0]]) / self.long[k] * (inside[k] if side[k] > 0 else -inside[k])
        out.append((float(x) - self.bumper, float(y)))
    return out

  @staticmethod
  def edges(roads) -> list[tuple[np.ndarray, np.ndarray]]:
    """The left and the right edge of every road"""
    return [(roads.left[a:b], roads.right[a:b]) for a, b in roads.spans]

  def lay(self, roads, center):
    """The roads as pieces in our frame, moved sideways like the drawn ones"""
    self.center = center.reshape(-1, 2) + (0.0, self.shift)
    index = np.concatenate([np.arange(a, b - 1) for a, b in roads.spans]) if roads.spans else np.zeros(0, int)
    road = np.concatenate([np.full(max(b - a - 1, 0), i) for i, (a, b) in enumerate(roads.spans)]) if roads.spans else index
    near = np.hypot(*(self.center[index]).T) < 170.0
    index, self.road = index[near], road[near]
    self.start, self.along_ = self.center[index], self.center[index + 1] - self.center[index]
    self.long2 = np.maximum((self.along_ ** 2).sum(axis=1), 1e-9)
    self.long = np.sqrt(self.long2)
    self.room = roads.half[index] - KERB
    kinds = np.array(roads.kinds, dtype=float).reshape(-1, 3)[self.road] if roads.kinds else np.zeros((len(index), 3))
    self.single, self.lanes_ = kinds[:, 2] > 0, kinds[:, 0] * self.lane / 2  # beside the lanes of a half is the line that divides it from the other
    self.middle = (np.ceil(kinds[:, 0] / 2) - kinds[:, 0] / 2) * self.lane
    if not len(index):
      self.center = self.center[:0]

  def lost(self):
    """No map or no GPS: vehicles only stay on the plain road that is drawn then"""
    self.roads = self.spot = None

  def update(self, roads, pose, dt, lane=None, beside=(), edge=None, paint=(None, None)):
    """beside: (m to the left of us, oncoming) of each vehicle beside us. edge: m to the right edge of the road as it is seen, or None.
    paint: how the car sees the lines at our left and right, (kind, yellow) or None.
    lane: m from us to the middle of the lane that we are in, to the left, or None. Returns the way ahead, see trace()"""
    lat, lon, bearing = pose
    degree = math.radians(1) * 6378137.0
    east, north = (lon - roads.lon) * degree * math.cos(math.radians(roads.lat)), (lat - roads.lat) * degree
    s, c = math.sin(bearing), math.cos(bearing)
    turn = np.array([[s, -c], [c, s]])  # east, north -> forward, left
    center = (roads.center - (east, north)) @ turn if len(roads.center) else roads.center
    if roads is not self.roads:
      self.roads = roads
    own = self.nearest(center, roads.spans, roads.kinds)
    self.own = None if own is None else own[0]
    way = self.follow(roads, center, own, dt, lane, beside, edge, paint)
    if self.spot is not None:  # the middle of our lane on the map, from where we are: in its frame, with our direction
      self.spot = (east, north), (s, c), *self.spot
    self.lay(roads, center)
    return way

  def follow(self, roads, center, own, dt, lane, beside, edge, paint):
    self.spot = self.seen = None
    if own is None or abs(own[1]) > BESIDE + roads.half[roads.spans[own[0]][0]]:
      self.shift += -self.shift * min(1.0, dt / ROAD_TIME)
      self.held, self.own = False, None
      return None
    i, y, against = own
    count, _, one_way = roads.kinds[i] if roads.kinds else (0, 0, False)
    ours, half = self.ours(count, one_way, against), float(roads.half[roads.spans[i][0]])
    self.edge = None if edge is None else edge if self.edge is None else self.edge + (edge - self.edge) * min(1.0, dt / EDGE_TIME)

    def cost(move):
      m, at = move
      seen = 0.0 if self.edge is None else EDGE_WEIGHT * min(abs(at + half - self.edge), 4.0)
      k = round((at + parted(count, one_way) / 2) / self.lane - 0.5 + count / 2)
      return self.painted(k, ours, paint) + abs(m - self.shift) + MISFIT * self.misfits(at, count, ours, beside) + seen
    lanes = self.lanes(count, ours, one_way) if ours and (count > 1 or one_way) else [0.0]
    moves = [] if lane is None or (count < 2 and not one_way) else [(m, at) for at in lanes if abs(m := lane - y - at) < FARTHEST]
    if moves:  # the lane that fits to the vehicles beside us and to how the map lies already, also while we change from one to the next
      (goal, at), time = min(moves, key=cost), LANE_TIME
      self.seen = count, int(one_way), int(against), at
      self.spot = y + at, at > (ours - count / 2 - 1) * self.lane
    else:
      # without lines we stay in the lane that we are in, however GPS wanders
      here = -(y + self.shift)
      at = min(lanes, key=lambda x: abs(x - here))
      goal, time = -min(max(here, at - IN_LANE), at + IN_LANE) - y, LANE_TIME
      goal = goal if abs(goal) < FARTHEST else 0.0
    self.shift += (goal - self.shift) * min(1.0, dt / time)
    here = -(y + self.shift)
    out = here - min(max(here, min(lanes) - OFF_LANE), max(lanes) + OFF_LANE)
    if out and abs(self.shift + out) < FARTHEST:  # never among the oncoming traffic or beside the road
      self.shift += out * (min(1.0, dt / HOLD_TIME) if self.held else 1.0)
    self.held = True
    self.settled = abs(goal - self.shift) < 0.5
    return self.ahead(center, roads, i, against, -y)

  def ahead(self, center, roads, i, against, aside):
    """Along our road and on into the one that goes on most straight, `aside` to the left of its middle"""
    spans = roads.spans
    a, b = spans[i]
    p = center[a:b][::-1] if against else center[a:b]
    first = int(np.argmax(p[:, 0] > 0))
    before = max(first - 1, 0)
    d0, d1 = p[before, 0], p[first, 0]
    here = p[before] + (p[first] - p[before]) * (min(max(-d0 / (d1 - d0), 0.0), 1.0) if d1 > d0 else 0.0)
    way, used = [here, *p[first:]], {i}
    while math.hypot(*(way[-1] - here)) < AHEAD and len(way) > 1:
      end, out = way[-1], way[-1] - way[-2]
      out = out / max(math.hypot(*out), 1e-6)
      best = None
      for j, (a, b) in enumerate(spans):
        if j in used or b - a < 2:
          continue
        one_way = bool(roads.kinds) and roads.kinds[j][2]  # those are entered at their start only
        for q in (center[a:b],) if one_way else (center[a:b], center[a:b][::-1]):
          if math.hypot(*(q[0] - end)) < JOINT:
            go = q[1] - q[0]
            straight = float(go @ out) / max(math.hypot(*go), 1e-6)
            if straight > 0.64 and (best is None or straight > best[0]):  # up to 50 degrees
              best = straight, j, q
      if best is None:
        break
      used.add(best[1])
      way.extend(q for q in best[2][1:] if (q - end) @ out > 0.5)
      if way[-1] is end:
        break
    return self.trace(way, aside)

  def trace(self, points, aside):
    """The way from our bumper on, as places every PACE m: [forward], [left]. It leaves in the direction we point to and also goes around corners"""
    points = np.asarray(points, dtype=float)
    if len(points) < 2 or np.hypot(*np.diff(points, axis=0).T).sum() < 5.0:
      return None
    points = rounded_corners(spread(points, 1.0), 9)
    way = direction(points)
    line = points + np.column_stack((-way[:, 1], way[:, 0])) * aside - (self.bumper, 0.0)
    line = spread(line, 1.0)[int(round(self.bumper)):][:int(AHEAD)]
    out = drive(line)[::int(PACE)] if len(line) > 1 else []
    return ([round(x, 1) for x, _ in out], [round(y, 2) for _, y in out]) if len(out) > 1 else None

  def along(self, route, pose):
    """The same for the route: [(lon, lat)]. None where we are not on it"""
    lat, lon, bearing = pose
    k = math.radians(1) * 6378137.0
    p = (np.asarray(route, dtype=float) - (lon, lat)) * (k * math.cos(math.radians(lat)), k)
    s, c = math.sin(bearing), math.cos(bearing)
    p = p @ np.array([[s, -c], [c, s]])
    w = np.diff(p, axis=0)
    n = np.maximum((w * w).sum(axis=1), 1e-9)
    t = np.clip(-(p[:-1] * w).sum(axis=1) / n, 0.0, 1.0)
    foot = p[:-1] + w * t[:, None]
    away = np.hypot(foot[:, 0], foot[:, 1]) + 1e3 * (w[:, 0] <= 0)  # not the way back
    j = int(np.argmin(away))
    if away[j] > BESIDE:
      return None
    way = [foot[j]]
    for q in p[j + 1:]:
      if math.hypot(*(q - way[-1])) > 0.3:
        way.append(q)
      if math.hypot(*q) > AHEAD + 20:
        break
    if len(way) < 2:
      return None
    return self.trace(way, -float(foot[j, 1]))
