"""Red or green: the traffic light ahead, seen in the picture of the road camera. No net, only numpy, so that it costs little on the C4.

The driving model takes pictures and gives a path. It has no input for "red" or "green" and does not say what it has seen. This one says it, for our
own rules, the screen and the log. It never asks for brakes and never says go.

At night a light is a round lamp that hangs alone in the dark. What else shines: signs have neighbours that shine too, letters stand in a column or are
long, and the green of a shop is yellower than that of a signal. By day a lamp is small and pale but sits in a black box.
What it does not know: yellow, flashing lights, which lane a lamp is for, and how far away it is.
"""
import math
from collections import Counter, deque, namedtuple

import numpy as np

RED, GREEN = "red", "green"
Lamp = namedtuple("Lamp", "colour size x y w h")  # pixels of the camera, x and y are the left and upper edge

UPPER = 0.49        # of the picture: the lamps are above the horizon
NIGHT = 50          # mean brightness, darker is night
WINDOW, AGREE = 1.0, 0.5  # s, and the share of the looks in it that have to say the same
LEAST = 3           # looks
ABOVE = 3.8         # m from the camera up to a lamp


def colours(luma, chroma):
  """Hue in degrees, saturation and brightness, 0 to 1, of the upper part in half the size"""
  rows = int(chroma.shape[0] * UPPER)
  y = luma[:2 * rows].astype(np.float32)
  y = (y[::2, ::2] + y[1::2, ::2] + y[::2, 1::2] + y[1::2, 1::2]) / 4
  uv = chroma[:rows].astype(np.float32) - 128
  u, v = uv[..., 0], uv[..., 1]
  r, g, b = (np.clip(c, 0, 255) / 255 for c in (y + 1.402 * v, y - 0.344 * u - 0.714 * v, y + 1.772 * u))
  top, low = np.maximum(np.maximum(r, g), b), np.minimum(np.minimum(r, g), b)
  span = np.maximum(top - low, 1e-6)
  hue = np.where(top == r, (g - b) / span % 6, np.where(top == g, (b - r) / span + 2, (r - g) / span + 4)) * 60
  return hue, (top - low) / np.maximum(top, 1e-6), top


def is_red(hue):
  return (hue < 18) | (hue > 334)


def is_green(hue):  # a signal: bluish
  return (hue > 145) & (hue < 198)


def spots(mask, most=4000):
  """(x0, y0, x1, y1, pixels) of each connected spot. Runs of each row, joined with those of the row above that touch them, also by a corner"""
  edge = np.diff(np.pad(mask, ((0, 0), (1, 1))).astype(np.int8), axis=1)
  rows, starts = np.nonzero(edge == 1)
  ends = np.nonzero(edge == -1)[1]
  if len(rows) > most:
    return []
  parent = list(range(len(rows)))

  def root(i):
    while parent[i] != i:
      parent[i] = parent[parent[i]]
      i = parent[i]
    return i
  rows, starts, ends = rows.tolist(), starts.tolist(), ends.tolist()
  above = 0
  for i, row in enumerate(rows):
    while rows[above] < row - 1 or (rows[above] == row - 1 and ends[above] < starts[i]):
      above += 1
    j = above
    while j < i and rows[j] == row - 1 and starts[j] <= ends[i]:
      parent[root(j)] = root(i)
      j += 1
  out = {}
  for i, (row, x0, x1) in enumerate(zip(rows, starts, ends, strict=True)):
    s = out.setdefault(root(i), [x0, row, x1, row + 1, 0])
    s[0], s[2], s[3], s[4] = min(s[0], x0), max(s[2], x1), row + 1, s[4] + x1 - x0
  return list(out.values())


def part(x0, y0, x1, y1, m):
  return slice(max(y0 - m, 0), y1 + m), slice(max(x0 - m, 0), x1 + m)


def lamp(hue, sat, top, spot, night):
  """The colour of a spot that can be a signal, or None"""
  x0, y0, x1, y1, n = spot
  w, h = x1 - x0, y1 - y0
  if not (10 if night else 6) <= n or max(w, h) > 36 or not 0.5 < w / h < 2.7 or n < 0.5 * w * h:
    return None
  rim = part(x0, y0, x1, y1, 2)
  c = (sat[rim] > 0.42) & (top[rim] > 0.22)
  hues = hue[rim][c]
  if len(hues) < 0.35 * n:
    return None
  red, green = is_red(hues).mean(), is_green(hues).mean()
  if max(red, green) < 0.75:
    return None
  colour, own = (RED, is_red) if red > green else (GREEN, is_green)
  size = max(w, h)
  inner, outer = part(x0, y0, x1, y1, max(2, round(0.3 * size))), part(x0, y0, x1, y1, round(0.9 * size) + 2)
  ring = np.ones(top[outer].shape, bool)
  ring[inner[0].start - outer[0].start:inner[0].stop - outer[0].start, inner[1].start - outer[1].start:inner[1].stop - outer[1].start] = False
  if night:
    if (top[outer][ring] > 0.43).mean() > 0.06:
      return None
    for column in (slice(max(y0 - 2 * h, 0), max(y0 - h // 2, 0)), slice(y1 + h // 2, y1 + 2 * h)):  # the next letter of a sign
      place = column, slice(x0, x1)
      if top[place].size and ((top[place] > 0.3) & (sat[place] > 0.42) & own(hue[place])).mean() > 0.12:
        return None
    return colour
  # by day: the box around it is black. It is long, so above and below there can be sky right away, and beside the last lamp too
  band = top[y0:y1, max(x0 - 2 * size, 0):x1 + 2 * size] < 0.35
  left, right = (band[:, :size + size // 2], band[:, -size - size // 2:])
  return colour if band.mean() > 0.45 or max(left.mean(), right.mean()) > 0.95 else None


def lamps(luma, chroma):
  """The lamps in a picture, the largest first, and whether it is night. luma: [h, w], chroma: [h / 2, w / 2, 2]"""
  night = float(luma[::8, ::8].mean()) < NIGHT
  hue, sat, top = colours(luma, chroma)
  mask = top > 0.51 if night else (top > 0.45) & (sat > 0.4) & (is_red(hue) | is_green(hue))
  found = []
  for s in spots(mask):
    colour = lamp(hue, sat, top, s, night)
    if colour is not None:
      found.append(Lamp(colour, 4 * s[4], 2 * s[0], 2 * s[1], 2 * (s[2] - s[0]), 2 * (s[3] - s[1])))

  def letter(a):  # one right above the other in the same colour is no signal
    return any(b is not a and b.colour == a.colour and abs(a.x + a.w / 2 - b.x - b.w / 2) < 0.6 * max(a.w, b.w) and
               abs(a.y + a.h / 2 - b.y - b.h / 2) < 2.0 * max(a.h, b.h) for b in found)
  return sorted((a for a in found if not letter(a)), key=lambda a: -a.size), night


def distance(a, height, focal, pitch):
  """m to a lamp, roughly: they hang some 5 m high. One lower at the roadside comes out too far"""
  up = (height / 2 - a.y - a.h / 2) / focal - math.tan(pitch)
  return min(ABOVE / up, 300.0) if up > ABOVE / 300.0 else 300.0


class TrafficLight:
  """What the looks of the last second say together"""
  def __init__(self):
    self.looks = deque()
    self.state, self.since, self.lamp = None, 0.0, None

  def update(self, found, now):
    """found: as lamps() gives them. Returns RED, GREEN or None"""
    self.looks.append((now, found[0] if found else None))
    while self.looks and not 0.0 <= now - self.looks[0][0] < WINDOW:
      self.looks.popleft()
    counts = Counter(a.colour for _, a in self.looks if a is not None)
    state, n = counts.most_common(1)[0] if counts else (None, 0)
    if n < max(AGREE * len(self.looks), 2) or len(self.looks) < LEAST:
      state = None
    if state != self.state:
      self.state, self.since = state, now
    self.lamp = next((a for _, a in reversed(self.looks) if a is not None and a.colour == state), None)
    return state
