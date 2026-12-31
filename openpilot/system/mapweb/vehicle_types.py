#!/usr/bin/env python3
"""EXPERIMENT: which vehicles on the "視覺" page are cars, scooters, or trucks and buses, seen in the picture of the C4's road camera.

Only for the picture on the phone. Nothing that drives the car reads it, no message is sent, and it is off until the driver switches it on.

Three parts:
- `Recogniser` lives in server.py. It loads the net once while the car is off, and starts the second part only while a phone shows the page.
- `main` is that second part, a process of its own: YOLOX-nano on one of the small cores, with the lowest priority there is, two pictures a
  second at most and never busy more than 40 % of the time. The server tells it where the vehicles are that have no kind yet, and it looks at
  those (Aim). It says on its standard output what it sees, and it ends with the server.
- `Kinds` gives what was seen to the vehicles of the radar, and the widths that the car's own camera measures at night (stock_camera.py), which is
  always on. A vehicle does not change its kind, so it is remembered: one or a few pictures are enough.

The nets: YOLOX-nano 0.1.1rc0 (Megvii, Apache 2.0) for the enlarged part of the picture around one vehicle, and for the whole picture the same net as
Tony Wu trained it further on 8,287 pictures of Taiwan's roads (TonyBinheWu/sunnypilot f88fca0f, Apache 2.0). Each is the better one at its own task.
In his drives that one finds 357 of 703 scooters by day in the whole picture, the original 45. Enlarged (COCO val2017) it finds 78 % of the scooters
and 53 % of the cars, the original 84 % and 65 %. They run in onnxruntime (Microsoft, MIT). None of them is part of this branch: they are loaded, and
used only when their SHA-256 is right. Checked by hand:
  cd /data/openpilot && PYTHONPATH=. python3 openpilot/system/mapweb/vehicle_types.py check
"""
import hashlib
import itertools
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
import zipfile
from collections import deque
from pathlib import Path

SWITCH = Path("/data/ev6_vehicle_types")  # there: switched on
FOLDER = Path(os.environ.get("VEHICLE_TYPES_DIR", "/data/media/0/vehicle_types"))
RUNTIME = "onnxruntime-1.24.1"
WHEEL = "https://files.pythonhosted.org/packages/21/60/004401cd86525101ad8aa9eec301327426555d7a77fac89fd991c3c7aae6/" + \
        "onnxruntime-1.24.1-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl"
NET, OLD = "yolox_nano.onnx", "yolox_tiny.onnx"  # tiny took 1.8 s for a picture on the C4
WHOLE = "yolox_nano_tw.onnx"  # for the whole picture
FILES = {
  NET: ("https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx", 3659407,
        "c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d"),
  WHOLE: ("https://raw.githubusercontent.com/andy741217/carrotpilot/6d1ea5a9e6029bf4209dffdfe9afc548ad84a49e/yolox_nano_tw.onnx", 3714863,
          "31ca89dc28070fd313dba5ab26457db18e50c6a3fdcf5e2dc7dbee7c1a3834bd"),
  RUNTIME + ".whl": (WHEEL, 15016224, "780add442ce2d4175fafb6f3102cdc94243acffa3ab16eacc03dd627cc7b1b54"),
}
SPARE = 1024 ** 3        # bytes that stay free for the drives
SIZE = 416               # pixels, the net's picture
WHOLE_HEIGHT = 256       # of that one for the whole picture, as in its training: 60 % of the work
PERIOD, BUSY = 0.5, 0.4  # s between two pictures at least, and the share of one core's time that may go into them
IDLE = 3.0               # s between two pictures while there is no vehicle to find out about
SURE = {"scooter": 0.2, "person": 0.3, "car": 0.4, "large": 0.4}  # confidence that counts
SURE_WHOLE = {"scooter": 0.5, "person": 0.5, "car": 0.45, "large": 0.45}  # of the one for the whole picture, which is surer of itself. He uses 0.55
# The sum over the pictures that settles a kind. In the photos of COCO val2017 1 % of 373 cars looked like a scooter or a person, and of 55 riders from
# behind or in front the net saw the scooter for 69 %, the scooter or the person for 87 %. So one clear picture is enough for a scooter.
# Five drives on a dull day, 43 scooters and 19 cars: above 0.35 no car was taken for a scooter
SETTLED = {"scooter": 0.35, "car": 1.0, "large": 1.0}
NAMES = {0: "person", 1: "scooter", 2: "car", 3: "scooter", 5: "large", 7: "large"}  # of COCO: person, bicycle, car, motorcycle, bus, truck
CAMERA_BACK = 1.52       # m from the front bumper to the C4
HEIGHT = 1.22            # m, of the camera when the calibration does not say
WIDTHS = {"scooter": (0.3, 2.3), "car": (1.1, 6.0), "large": (1.7, 13.0)}  # m that a box can be wide, also seen from the side
OFF = {"scooter": 0.45, "car": 0.3, "large": 0.45}  # (log) between the distance on the ground and that of the radar. A car behind a scooter is not it
# m that a box may be beside its vehicle. Five drives with scooters (2026-12-27): beyond 15 m the radar fits within half a metre, nearer it is up to 1.2 m
# off. The lead is mostly one that only openpilot's model sees: standing it was 0.3 m left of the middle all the time, with the scooter 2 m left
ASIDE, ASIDE_LEAD = 1.2, 2.7
TOO_NEAR = 0.15           # (log) the distance on the ground came out that much too short in the same drives
LOOK = Path("/dev/shm/ev6_look.png" if os.path.isdir("/dev/shm") else "/tmp/ev6_look.png")  # what it saw last, while somebody wants to see it
SMALL_CORES = (0, 1, 2, 3)
TOO_FULL = 88            # % of memory
# From the angles of the car's own camera (stock_camera.py), m. Two nights: scooters 0.5 to 0.8, cars 1.5 to 2.1, one at 2.25. In between is undecided
MEASURED = {"scooter": (0.3, 1.1), "car": (1.4, 2.3), "large": (2.35, 3.2)}
TIMES = {"scooter": 10, "car": 10, "large": 25}  # measurements, 25 a second at most, of which AGREE have to say the same
AGREE, REMEMBERED = 0.8, 40
TOLD = 3                  # times in a row, 15 a second at most, that the object list of the car's own camera has to call it the same
SIDEWAYS = 20.0, 0.06    # m and angle: nearer than this and beside our way, the side of a car makes it wide. It does not count as large


# ---- Part 1: the vehicles of the radar and what was seen ----
class Target:
  numbers = itertools.count()

  def __init__(self, d, lat, t):
    self.number = next(self.numbers)
    self.d, self.lat, self.speed, self.t, self.lead = d, lat, 0.0, t, False
    self.scores, self.picture = {}, None
    self.widths, self.measured = deque(maxlen=REMEMBERED), None
    self.echo = None    # by the echo of the front radar, see Echoes there
    self.passed = None  # by its length when it went by, see Lengths in stock_camera.py
    self.told, self.heard = None, deque(maxlen=TOLD)  # by the object list of the car's own camera, and what that said last

  @property
  def kind(self):
    return self.picture or self.told or self.measured or self.echo or self.passed

  def measure(self, width):
    """The kind stays until enough measurements say something else"""
    behind = self.d > SIDEWAYS[0] or abs(self.lat) < SIDEWAYS[1] * self.d  # we look at its back or front
    self.widths.append((width, behind))
    for kind, (low, high) in MEASURED.items():
      last = [low < w < high for w, b in self.widths if b or kind != "large"][-TIMES[kind]:]
      if len(last) == TIMES[kind] and sum(last) >= AGREE * len(last) and low < width < high and (behind or kind != "large"):
        self.measured = kind

  def see(self, kind, confidence):
    self.scores = {k: 0.8 * s for k, s in self.scores.items()}
    self.scores[kind] = self.scores.get(kind, 0.0) + confidence
    best = max(self.scores, key=self.scores.get)
    if self.scores.get("scooter", 0.0) > SETTLED["scooter"] and self.scores["scooter"] > 0.6 * self.scores[best]:
      self.picture = "scooter"  # the box of a car can be that of its neighbour, one of a scooter hardly ever is
      return
    others = sum(s for k, s in self.scores.items() if k != best)
    if self.scores[best] > SETTLED[best] and self.scores[best] > 1.5 * others:
      self.picture = best


class Kinds:
  KEEP = 1.5     # s that a vehicle the radar lost is remembered
  LENGTH, BESIDE = 7.0, 12.0  # m: beside us another radar takes over, and that one sees the other end of the vehicle
  HISTORY = 4.0  # s, a picture is older than its answer
  WAITS = 2.0    # s that a scooter in the picture waits for the radar to find it, from the time of the picture

  def __init__(self):
    self.targets, self.history, self.waiting = [], deque(), []

  def update(self, vehicles, now):
    """vehicles: (forward from the bumper, left, ...), 20 times a second. Returns the kind of each, None when it is not known"""
    self.targets, pairs = [x for x in self.targets if 0 <= now - x.t < self.KEEP], []
    for i, (d, lat, *_) in enumerate(vehicles):
      for j, x in enumerate(self.targets):
        dt = now - x.t
        gap, side = abs(x.d + x.speed * dt - d), abs(x.lat - lat)
        if gap < 4 and side < 1.2:
          pairs.append((gap + 2 * side, i, j))
        elif gap < self.LENGTH and side < 1.4 and -self.BESIDE < d < self.BESIDE:
          pairs.append((100 + gap + 2 * side, i, j))  # after all others
    mine, taken = {}, set()
    for _, i, j in sorted(pairs):
      if i not in mine and j not in taken:
        mine[i] = self.targets[j]
        taken.add(j)
    for i, (d, lat, *kind) in enumerate(vehicles):
      x = mine.get(i)
      if x is None:
        x = mine[i] = Target(d, lat, now)
        self.targets.append(x)
      elif now > x.t:
        x.speed += 0.2 * (min(max((d - x.d) / (now - x.t), -70.0), 70.0) - x.speed)
      x.d, x.lat, x.t, x.lead = d, lat, now, kind[:1] == ["lead"]
    self.waiting = [w for w in self.waiting if 0 <= now - w[0] < self.WAITS]
    for w in list(self.waiting):
      _, kind, confidence, left, away = w
      near = [(abs(x.lat - left) + 0.3 * abs(x.d + CAMERA_BACK - away), i) for i, x in mine.items() if x.picture is None and x.d > 0 and
              abs(x.lat - left) < (ASIDE_LEAD if x.lead else ASIDE) and abs(x.d + CAMERA_BACK - away) < 0.35 * away]
      if near:
        self.waiting.remove(w)
        mine[min(near)[1]].see(kind, confidence)
    order = [mine[i] for i in range(len(vehicles))]
    self.history.append((now, [(x.d, x.lat, x) for x in order]))
    while self.history and not 0 <= now - self.history[0][0] < self.HISTORY:
      self.history.popleft()
    return self.now()

  def now(self):
    """The kinds of the vehicles of the last update"""
    return [x.kind for _, _, x in self.history[-1][1]] if self.history else []

  def unknown(self):
    """[number, degrees to the right, m from the camera, taken for a car] of the vehicles ahead that have no kind yet, or seem to be cars: a scooter
    beside a car can be taken for one at first"""
    return [[x.number, round(math.degrees(math.atan2(-lat, d + CAMERA_BACK)), 1), round(math.hypot(d + CAMERA_BACK, lat), 1), int(x.kind == "car")]
            for d, lat, x in (self.history[-1][1] if self.history else []) if x.picture in (None, "car") and x.measured is None and x.told is None and 0.0 < d < 90.0]

  def measure(self, widths):
    """The widths in m, or None, of the vehicles of the last update"""
    for (_, _, x), width in zip(self.history[-1][1], widths, strict=True):
      if width is not None:
        x.measure(width)

  def last(self):
    """The vehicles of the last update"""
    return [x for _, _, x in self.history[-1][1]] if self.history else []

  def echo(self, kinds):
    """The kinds by the echo of the front radar, None when it is not clear"""
    for x, kind in zip(self.last(), kinds, strict=True):
      if kind is not None:
        x.echo = kind

  def pass_by(self, kinds):
    """The kinds by the length of those that went by, None when it is not known. The least sure of all"""
    for x, kind in zip(self.last(), kinds, strict=True):
      if kind is not None:
        x.passed = kind

  def tell(self, kinds):
    """What the car's own camera calls the vehicles of the last update, None when it does not say. Ahead only, but the vehicle keeps it: a scooter
    that we pass is still one behind us, where the corner radars follow it. They cannot tell what it is before it has gone by"""
    for (_, _, x), kind in zip(self.history[-1][1], kinds, strict=True):
      if kind is not None:
        x.heard.append(kind)
        if len(x.heard) == TOLD and len(set(x.heard)) == 1:
          x.told = kind

  def forget_pictures(self):
    for x in self.targets:
      x.scores, x.picture = {}, None

  def result(self, t, boxes):
    """boxes: [kind, confidence, left edge, right edge, distance on the ground], degrees to the right and m from the camera, at the time t"""
    if not self.history:
      return
    at, vehicles = min(self.history, key=lambda h: abs(h[0] - t))
    if abs(at - t) > 0.15:
      return
    pairs = []
    for i, (d, lat, x) in enumerate(vehicles):
      if d < 0.0:
        continue
      away = math.hypot(d + CAMERA_BACK, lat)
      angle = math.degrees(math.atan2(-lat, d + CAMERA_BACK))
      for j, (kind, _confidence, left, right, ground) in enumerate(boxes):
        aside = away * math.tan(math.radians(min(abs(angle - (left + right) / 2), 80)))
        width = 2 * away * math.tan(math.radians(right - left) / 2)
        if aside > max(ASIDE_LEAD if x.lead else ASIDE, width / 2):
          continue
        off = abs(math.log(ground / away) + TOO_NEAR) if ground else 0.3  # unknown when the box reaches the lower edge of the picture
        if off < OFF[kind] and WIDTHS[kind][0] < width < WIDTHS[kind][1]:
          pairs.append(((0.0 if kind == "scooter" else 0.3) + 2 * off + aside, i, j, aside))
    cars, seen = set(), set()
    for _, i, j, aside in sorted(pairs):
      if i not in cars and j not in seen:
        cars.add(i)
        seen.add(j)
        vehicles[i][2].see(boxes[j][0], boxes[j][1] * (1 - 0.15 * aside))
    for j, (kind, confidence, left, right, ground) in enumerate(boxes):
      if j not in seen and kind == "scooter" and ground and ground < 40 and confidence > SETTLED[kind]:
        away = ground * math.exp(TOO_NEAR)
        if not WIDTHS[kind][0] < 2 * away * math.tan(math.radians(right - left) / 2) < WIDTHS[kind][1]:
          continue
        self.waiting.append((t, kind, confidence, -away * math.tan(math.radians((left + right) / 2)), away))


# ---- Part 2: the process that looks at the camera ----
def sample(plane, x0, y0, width, height, out_w, out_h):
  """A part of the picture in another size, bilinear"""
  import numpy as np

  def places(start, size, out, limit):
    p = np.clip(start + (np.arange(out) + 0.5) * size / out - 0.5, 0, limit - 1.001)
    i = p.astype(np.int32)
    return i, (p - i).astype(np.float32)
  y, fy = places(y0, height, out_h, plane.shape[0])
  x, fx = places(x0, width, out_w, plane.shape[1])
  fy = fy.reshape(-1, *[1] * (plane.ndim - 1))
  fx = fx.reshape(1, -1, *[1] * (plane.ndim - 2))
  rows = plane[y] * (1 - fy) + plane[y + 1] * fy
  return rows[:, x] * (1 - fx) + rows[:, x + 1] * fx


def picture(luma, chroma, view, tall=SIZE, clearer=True):
  """The net's picture [1, 3, tall, SIZE], blue first, of the part (x, y, width, height), and how many of its pixels are one of the camera"""
  import numpy as np
  x, y, w, h = view
  scale = min(SIZE / w, tall / h)
  ow, oh = round(w * scale), round(h * scale)
  if scale < 0.5:  # the mean of 2 x 2 first, or thin things fall between the samples
    a = luma[:luma.shape[0] // 2 * 2, :luma.shape[1] // 2 * 2].astype(np.float32)
    grey = sample((a[::2, ::2] + a[1::2, ::2] + a[::2, 1::2] + a[1::2, 1::2]) / 4, x / 2, y / 2, w / 2, h / 2, ow, oh)
  else:
    grey = sample(luma, x, y, w, h, ow, oh)
  # Brighter and with more contrast: on a dull day the net found the scooters in 30 % of the pictures in place of 19 %
  if clearer:  # the net for the whole picture was trained without
    low, high = np.percentile(grey[::4, ::4], (1, 99))
    grey = (grey - low) * (235 / max(high - low, 40))
  uv = sample(chroma, x / 2, y / 2, w / 2, h / 2, ow, oh) - 128
  u, v = uv[..., 0], uv[..., 1]
  out = np.full((1, 3, tall, SIZE), 114, np.float32)
  for i, c in enumerate((grey + 1.772 * u, grey - 0.344 * u - 0.714 * v, grey + 1.402 * v)):
    out[0, i, :oh, :ow] = np.clip(c, 0, 255)
  return out, scale


class Aim:
  """Where to look: at the vehicle that has no kind yet and was looked at least, the nearest first, large enough for the net. When all have one or are
  hard to tell, now and then at the whole picture, which also puts mistakes right. So does every EVERYth look while there are some to find out about:
  the whole picture shows several at once"""
  TALL, PARTS, LEAST, ENOUGH = 1.7, 5, 200, 6  # m; a view is so many vehicles high; pixels; looks at one vehicle before it has to wait
  EVERY = 3
  CAR = 3  # looks fewer at one that seems to be a car

  def __init__(self):
    self.looks, self.camera, self.whole, self.turn = {}, None, False, 0

  def places(self, targets):
    """(looks, m, number, pixel) of those that the camera can see"""
    width, focal, yaw = self.camera
    seen = ((self.looks.get(n, 0) + self.CAR * car, away, n, width / 2 + focal * math.tan(math.radians(min(max(angle, -80), 80)) + yaw))
            for n, angle, away, car in targets)
    return [p for p in seen if 0.03 * width < p[3] < 0.97 * width]

  def wanted(self, targets):
    """Is there one that was not looked at enough"""
    return any(looks < self.ENOUGH for looks, *_ in self.places(targets))

  def __call__(self, targets, width, height, focal, pitch, yaw, up):
    """targets: as Kinds.unknown. Returns the part of the picture (x, y, width, height) and how many s it may wait"""
    self.looks = {n: self.looks.get(n, 0) for n, *_ in targets}
    self.camera = width, focal, yaw
    places = self.places(targets)
    wait = 0.0 if self.wanted(targets) else IDLE
    self.turn = 0 if wait else (self.turn + 1) % self.EVERY
    self.whole = not self.whole if wait else self.turn == 0
    if not places or self.whole:  # then in turn with the one that was looked at least
      return (0, 0, width, height), wait
    _, away, n, x = min(places)
    self.looks[n] += 1
    tall = focal * self.TALL / away
    side = round(max(self.PARTS * tall, self.LEAST))
    if side >= height:
      return (0, 0, width, height), wait
    beside = [p[3] for p in places if p[0] < self.ENOUGH and abs(p[3] - x) < side - 2 * tall and p[1] < 2 * away]  # as many as there is room for
    x = min(max((min(beside, default=x) + max(beside, default=x)) / 2, x + tall - side / 2), x - tall + side / 2)
    for p in places:
      if p[2] != n and abs(p[3] - x) < side / 2 - 0.5 * tall and p[1] < 2 * away:
        self.looks[p[2]] += 1
    y = height / 2 - focal * math.tan(pitch) + focal * up / away - tall / 2
    return (round(min(max(x - side / 2, 0), width - side)), round(min(max(y - side / 2, 0), height - side)), side, side), wait


def decode(out, view, scale, tall=SIZE, sure=SURE):
  """The boxes [kind, confidence, x0, y0, x1, y1] in pixels of the camera. One box for one thing, whatever its kind"""
  import numpy as np
  grid, step = [], []
  for s in (8, 16, 32):
    y, x = np.mgrid[:tall // s, :SIZE // s]
    grid.append(np.stack((x, y), 2).reshape(-1, 2))
    step.append(np.full((len(grid[-1]), 1), s))
  grid, step = np.concatenate(grid), np.concatenate(step)
  kinds = np.array(list(NAMES))
  scores = out[:, 4:5] * out[:, 5 + kinds]
  best, value = kinds[scores.argmax(1)], scores.max(1)
  both = scores[:, list(NAMES).index(3)] > sure["scooter"]  # a rider and the scooter are one shape: both count
  keep = value > np.array([sure[NAMES[k]] for k in NAMES])[scores.argmax(1)]
  out, grid, step = (np.concatenate((a, a[both & (best == 0)])) for a in (out, grid, step))
  more = np.flatnonzero(both & (best == 0))
  best, value = np.concatenate((best, np.full(len(more), 3))), np.concatenate((value, scores[more, list(NAMES).index(3)]))
  keep = np.concatenate((keep, np.full(len(more), True)))
  middle, size = (out[keep, :2] + grid[keep]) * step[keep], np.exp(np.minimum(out[keep, 2:4], 8)) * step[keep]
  low, high = middle - size / 2, middle + size / 2
  found, best, value = [], best[keep], value[keep]
  for i in np.argsort(-value):
    for f in found:
      if (best[i] == 0) != (best[f] == 0):  # a person on it is no other vehicle
        continue
      shared = np.prod(np.clip(np.minimum(high[i], high[f]) - np.maximum(low[i], low[f]), 0, None))
      if shared > 0.5 * (np.prod(high[i] - low[i]) + np.prod(high[f] - low[f]) - shared):
        break
    else:
      found.append(i)
  x, y, w, h = view
  return [[NAMES[int(best[i])], float(value[i]), *(float(min(max(p / scale, 0), m)) + o for p, m, o in
           ((low[i][0], w, x), (low[i][1], h, y), (high[i][0], w, x), (high[i][1], h, y)))] for i in found]


def riders(boxes):
  """The boxes without persons: one on a scooter makes it surer, one alone at the place of a vehicle of the radar is taken for a rider whose scooter the
  net did not see, and one in or in front of a car says nothing"""
  persons, out = [b for b in boxes if b[0] == "person"], [list(b) for b in boxes if b[0] != "person"]
  for _, confidence, x0, y0, x1, y1 in persons:
    wide, near = x1 - x0, None
    for b in out:
      across = min(x1, b[4]) - max(x0, b[2])
      if b[0] == "scooter" and across > 0.4 * min(wide, b[4] - b[2]) and y0 - 0.3 * (y1 - y0) < b[3] < y1 + 0.3 * (y1 - y0):
        near = b
        break
      if b[0] != "scooter" and across > 0.6 * wide and b[3] < y1 and y1 < b[5] + 0.1 * (b[5] - b[3]):
        near = False
    if near:
      near[1] = 1 - (1 - near[1]) * (1 - 0.6 * confidence)
      near[2:] = min(near[2], x0), min(near[3], y0), max(near[4], x1), max(near[5], y1)
    elif near is None:
      out.append(["scooter", 0.6 * confidence, x0, y0, x1, y1 + 0.12 * (y1 - y0)])  # the feet are not on the road
  return out


def to_road(boxes, view, width, height, focal, pitch, yaw, up=HEIGHT):
  """[kind, confidence, left, right, distance]. A box cut off at the side of its view says nothing about the kind and is left out"""
  out = []
  horizon = -math.tan(pitch)
  for kind, confidence, x0, _, x1, y1 in boxes:
    if x0 < view[0] + 3 or x1 > view[0] + view[2] - 3:
      continue
    left, right = (math.degrees(math.atan((x - width / 2) / focal) - yaw) for x in (x0, x1))
    down = (y1 - height / 2) / focal - horizon
    ground = None if y1 > view[1] + view[3] - 4 else up / down if down > up / 150 else 150.0
    out.append([kind, round(confidence, 2), round(left, 2), round(right, 2), ground and round(ground, 1)])
  return out


def focal_length(width):
  return 1522.0 * 3 / 4 if width == 1344 else 2648.0 * width / 1928


class Net:
  def __init__(self, folder=FOLDER):
    if (folder / RUNTIME).is_dir():
      sys.path.insert(0, str(folder / RUNTIME))
    import onnxruntime
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    options.enable_cpu_mem_arena = False
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    def session(name):
      return onnxruntime.InferenceSession(str(folder / name), options, providers=["CPUExecutionProvider"])
    self.session = session(NET)
    self.whole = session(WHOLE) if there(folder, WHOLE) else None  # without it the other one does both
    self.name = self.session.get_inputs()[0].name

  def look(self, luma, chroma, view):
    """The boxes, persons too, and what the net got with its scale"""
    if self.whole is not None and tuple(view) == (0, 0, luma.shape[1], luma.shape[0]):
      data, scale = picture(luma, chroma, view, WHOLE_HEIGHT, clearer=False)
      found = self.whole.run(None, {self.whole.get_inputs()[0].name: data})[0][0]
      return decode(found, view, scale, WHOLE_HEIGHT, SURE_WHOLE), data, scale
    data, scale = picture(luma, chroma, view)
    return decode(self.session.run(None, {self.name: data})[0][0], view, scale), data, scale


def draw(data, boxes, targets, view, scale, camera):
  """What the net got, as PNG: boxes of scooters green, cars white, large ones orange, persons blue. The yellow lines are where the radar has a vehicle,
  they end where it stands on the road"""
  import struct
  import zlib

  import numpy as np
  width, height, focal, pitch, yaw, up = camera
  image = np.ascontiguousarray(np.clip(data[0, ::-1], 0, 255).astype(np.uint8).transpose(1, 2, 0))
  high = len(image)

  def frame(x0, y0, x1, y1, colour):
    x0, x1 = (int(min(max(p, 0), SIZE - 2)) for p in (x0, x1))
    y0, y1 = (int(min(max(p, 0), high - 2)) for p in (y0, y1))
    image[y0:y1 + 2, (x0, x0 + 1, x1, x1 + 1)] = colour
    image[(y0, y0 + 1, y1, y1 + 1), x0:x1 + 2] = colour
  colours = {"scooter": (40, 230, 90), "car": (255, 255, 255), "large": (255, 150, 30), "person": (70, 150, 255)}
  for kind, _, *b in boxes:
    frame(*((p - view[i % 2]) * scale for i, p in enumerate(b)), colours[kind])
  for _, angle, away, *_ in targets:
    x = (width / 2 + focal * math.tan(math.radians(min(max(angle, -80), 80)) + yaw) - view[0]) * scale
    y = (height / 2 - focal * math.tan(pitch) + focal * up / away - view[1]) * scale
    if 0 < x < SIZE and y > 0:
      tall = focal * 1.7 / away * scale
      frame(x, y - tall, x, y, (255, 220, 0))
      frame(x - 6, y, x + 6, y, (255, 220, 0))
  rows = np.concatenate((np.zeros((high, 1), np.uint8), image.reshape(high, -1)), 1).tobytes()

  def part(name, body):
    return struct.pack(">I", len(body)) + name + body + struct.pack(">I", zlib.crc32(name + body))
  return b"\x89PNG\r\n\x1a\n" + part(b"IHDR", struct.pack(">IIBBBBB", SIZE, high, 8, 2, 0, 0, 0)) + part(b"IDAT", zlib.compress(rows, 1)) + part(b"IEND", b"")


def step_back():
  """Behind everything else on the C4, and the first to go when the memory runs out"""
  for f in (lambda: os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0)), lambda: os.nice(19), lambda: os.sched_setaffinity(0, SMALL_CORES),
            lambda: Path("/proc/self/oom_score_adj").write_text("1000")):
    try:
      f()
    except (OSError, AttributeError):
      pass


def planes(buf):
  import numpy as np
  data = np.frombuffer(buf.data, np.uint8)
  w, h, stride = buf.width, buf.height, buf.stride
  luma = data[:stride * h].reshape(h, stride)[:, :w]
  chroma = data[buf.uv_offset:buf.uv_offset + stride * (h // 2)].reshape(h // 2, stride)[:, :w].reshape(h // 2, w // 2, 2)
  return luma.copy(), chroma.copy()  # the camera writes into it again


def main():
  step_back()
  targets, show = [], [False]

  def listen():
    for line in sys.stdin.buffer:
      try:
        message = json.loads(line)
        targets[:], show[0] = message["targets"], message["show"]
      except (ValueError, KeyError, TypeError):  # the server left out a part of it
        pass
    os._exit(0)  # the server is gone
  threading.Thread(target=listen, daemon=True).start()

  def say(**values):
    print(json.dumps(values), flush=True)
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal import messaging
  from openpilot.cereal.visionipc import VisionStreamType
  sm = messaging.SubMaster(["deviceState", "extrinsicsCalibration"])
  camera = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  net, aim, before = Net(), Aim(), None
  while True:
    sm.update(0)
    device, calibration = sm["deviceState"], sm["extrinsicsCalibration"]
    if sm.seen["deviceState"] and (device.memoryUsagePercent > TOO_FULL or int(device.thermalStatus.raw) >= 2):
      say(pause="記憶體快滿" if device.memoryUsagePercent > TOO_FULL else "C4 太熱")
      time.sleep(5)
      continue
    if not camera.is_connected() and not camera.connect(False):
      time.sleep(1)
      continue
    buf = camera.recv()
    if buf is None or len(calibration.rpyCalib) != 3:
      time.sleep(0.2)
      continue
    t, cpu = time.monotonic(), time.thread_time()
    luma, chroma = planes(buf)
    height, width = luma.shape
    _, pitch, yaw = calibration.rpyCalib
    up = calibration.height[0] if len(calibration.height) and 0.8 < calibration.height[0] < 2.0 else HEIGHT
    focal = focal_length(width)
    asked = list(targets)
    view, wait = aim(asked, width, height, focal, pitch, yaw, up)
    found, data, scale = net.look(luma, chroma, view)
    boxes = to_road(riders(found), view, width, height, focal, pitch, yaw, up)
    if show[0]:
      try:
        new = LOOK.with_suffix(".new")
        new.write_bytes(draw(data, found, asked, view, scale, (width, height, focal, pitch, yaw, up)))
        os.replace(new, LOOK)
      except OSError:
        pass
    took = time.monotonic() - t
    used = time.thread_time() - cpu
    say(t=t, ms=round(1000 * took), cpu=round(1000 * used), every=None if before is None or wait else round(t - before, 1), boxes=boxes)
    before = None if wait else t
    time.sleep(max(PERIOD - took, used / BUSY - took, 0.05))
    while time.monotonic() - t < wait and not aim.wanted(list(targets)):
      time.sleep(0.1)


# ---- Part 3: in the server ----
def there(folder, name) -> bool:
  try:
    return (folder / name).stat().st_size == FILES[name][1]
  except OSError:
    return False


def ready(folder=FOLDER) -> bool:
  """Enough to work with, see Net"""
  return there(folder, NET) and (folder / RUNTIME / "complete").exists()


def complete(folder=FOLDER) -> bool:
  return ready(folder) and there(folder, WHOLE)


def fetch(folder, name, show, allowed):
  url, size, digest = FILES[name]
  part = folder / (name + ".part")
  sha, have = hashlib.sha256(), 0
  with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "openpilot"}), timeout=30) as response, open(part, "wb") as f:
    while data := response.read(256 * 1024):
      if not allowed():
        raise OSError("等待熄火和 Wi-Fi")
      have += len(data)
      if have > size:
        raise OSError("檔案大小不對")
      sha.update(data)
      f.write(data)
      show(have)
    f.flush()
    os.fsync(f.fileno())
  if have != size or sha.hexdigest() != digest:
    part.unlink()
    raise OSError("檔案核對失敗")
  os.replace(part, folder / name)


def load(show=lambda text: None, allowed=lambda: True, folder=FOLDER):
  """Raises OSError when it did not work. Everything is on the disk before it gets the name under which it is used"""
  if complete(folder):
    return
  if platform.machine() != "aarch64" or sys.version_info[:2] != (3, 12):
    raise OSError("這台裝置不支援")
  folder.mkdir(parents=True, exist_ok=True)
  if shutil.disk_usage(folder).free < SPARE:
    raise OSError("空間不足")
  total, before = sum(size for _, size, _ in FILES.values()), 0
  for name, (_, size, _) in FILES.items():
    if not (folder / name).exists() and not (name == RUNTIME + ".whl" and (folder / RUNTIME / "complete").exists()):
      fetch(folder, name, lambda have, before=before: show(f"下載中 {100 * (before + have) // total}%"), allowed)
    before += size
  if not (folder / RUNTIME / "complete").exists():
    unpack(folder)
  (folder / OLD).unlink(missing_ok=True)


def unpack(folder):
  new, wheel = folder / (RUNTIME + ".new"), folder / (RUNTIME + ".whl")
  shutil.rmtree(new, ignore_errors=True)
  with zipfile.ZipFile(wheel) as z:
    for name in z.namelist():  # the rest is for making and changing nets
      if name.startswith("onnxruntime/capi/") or name in ("onnxruntime/__init__.py", "onnxruntime/LICENSE", "onnxruntime/ThirdPartyNotices.txt"):
        z.extract(name, new)
  os.sync()
  (new / "complete").touch()
  shutil.rmtree(folder / RUNTIME, ignore_errors=True)
  os.replace(new, folder / RUNTIME)
  wheel.unlink()
  os.sync()


class Recogniser:
  """Starts and ends the process. `watched`: does a phone show the page, `driving`: is the car on, `online`: Wi-Fi that costs nothing"""
  LINGER = 20.0  # s that the process stays when nobody looks any more
  TRIES = 3      # starts in one drive

  def __init__(self, watched, driving, online, log=lambda message: None, command=None):
    self.watched, self.driving, self.online, self.log = watched, driving, online, log
    self.command = command or [sys.executable, "-m", "openpilot.system.mapweb.vehicle_types"]
    self.on, self.status = SWITCH.exists(), ""
    self.results, self.process, self.started, self.seen = deque(maxlen=10), None, 0, -1e9
    self.told, self.every, self.shown = -1e9, None, -1e9
    threading.Thread(target=self._run, daemon=True).start()

  def switch(self, on):
    if on:
      SWITCH.write_text("1\n")
    else:
      SWITCH.unlink(missing_ok=True)
    self.on, self.started = on, 0

  def tell(self, targets, now):
    """The vehicles without a kind (Kinds.unknown), for the process"""
    process = self.process
    if process is None or 0 <= now - self.told < 0.25:
      return
    self.told = now
    try:
      show = time.monotonic() - self.shown < 5.0
      os.write(process.stdin.fileno(), json.dumps({"targets": targets[:20], "show": show}).encode() + b"\n")
    except (OSError, ValueError):  # it is gone, or does not read
      pass

  def look(self):
    """The picture that was looked at last. The process makes one only while somebody asks"""
    self.shown = time.monotonic()
    try:
      return LOOK.read_bytes() if self.process is not None and time.time() - LOOK.stat().st_mtime < 15.0 else None  # noqa: TID251
    except OSError:
      return None

  def show(self):
    return {"on": self.on, "status": self.status if self.on else ""}

  def _run(self):
    wait = 0.0
    while True:
      try:
        wait = self.step(time.monotonic())
      except Exception as e:  # the map goes on without it
        self.status = str(e)[:60] if type(e) is OSError else type(e).__name__
        self.log(f"vehicle types: {e!r}")
        wait = 30.0
      deadline, on = time.monotonic() + wait, self.on
      while time.monotonic() < deadline and self.on == on:
        time.sleep(0.5)

  def step(self, now) -> float:
    """Returns the seconds until the next one"""
    driving = self.driving()
    if self.watched():
      self.seen = now
    if not driving:
      self.started = 0
    wanted = self.on and driving and now - self.seen < self.LINGER and ready()
    if self.process is not None and (not wanted or self.process.poll() is not None):
      if wanted:
        self.status = "辨識程式停了"
        self.log(f"vehicle types: ended with {self.process.returncode}")
      self.close()
      return 5.0 if wanted else 0.5
    if not self.on or self.process is not None:
      return 0.5
    if not ready():
      if driving or not self.online():
        self.status = "等待熄火和 Wi-Fi 下載（最多 23 MB）"
        return 3.0
      self.load()
      return 0.5
    if not driving and not complete() and self.online():  # from before the net for the whole picture
      self.load()
    if not wanted:
      self.status = "準備好了" if complete() else "準備好了，整張畫面的模型等 Wi-Fi 下載"
    elif self.started >= self.TRIES:
      self.status = "辨識程式開不起來"
    else:
      self.started += 1
      self.status = "啟動中"
      process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
      os.set_blocking(process.stdin.fileno(), False)  # the map never waits for it
      self.process = process
      threading.Thread(target=self._read, args=(self.process,), daemon=True).start()
    return 0.5

  def load(self):
    load(lambda text: setattr(self, "status", text), lambda: self.on and not self.driving() and self.online())

  def _read(self, process):
    for line in process.stdout:
      if process is not self.process:
        return
      try:
        message = json.loads(line)
        if "pause" in message:
          self.status = "暫停：" + message["pause"]
        else:
          self.results.append((message["t"], message["boxes"]))
          if message.get("every"):
            self.every = message["every"]
          self.status = f"辨識中，每張 {message['ms'] / 1000:.1f} 秒" + (f"，每 {self.every:.1f} 秒看一次" if self.every else "")
      except (ValueError, KeyError, TypeError):
        pass

  def close(self):
    process, self.process = self.process, None
    process.stdin.close()  # it ends by itself
    try:
      process.wait(2)
    except subprocess.TimeoutExpired:
      process.kill()
      process.wait()
    self.results.clear()


def check():
  """By hand, with the car off: loads what is missing, then measures how long one picture takes under the same conditions as on the road"""
  import numpy as np
  load(lambda text: print(f"\r{text}    ", end="", flush=True))
  step_back()
  net, rng, times = Net(), np.random.default_rng(0), []
  luma, chroma = rng.integers(0, 255, (760, 1344), np.uint8), rng.integers(0, 255, (380, 672, 2), np.uint8)
  for i in range(12):
    t, cpu = time.monotonic(), time.thread_time()
    net.look(luma, chroma, (0, 0, 1344, 760) if i % 2 else (400, 200, 400, 400))
    times.append((time.monotonic() - t, time.thread_time() - cpu))
    time.sleep(0.5)
  wall, cpu = (sorted(1000 * x[k] for x in times[2:]) for k in (0, 1))
  memory = next((x.split()[1] for x in Path("/proc/self/status").read_text().splitlines() if x.startswith("VmRSS")), "0")
  print(f"\n每張 {wall[len(wall) // 2]:.0f} ms，最慢 {wall[-1]:.0f} ms，CPU {cpu[len(cpu) // 2]:.0f} ms，記憶體 {int(memory) // 1024} MB")


if __name__ == "__main__":
  check() if sys.argv[1:] == ["check"] else main()
