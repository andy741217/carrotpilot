"""Free parking spaces beside the car, out of the sector scan of the two corner radars. For the picture on the phone only: nothing here moves the car.

Each side gives 56 distances 20 times a second, and it sees what stands. From the 21st on they are 2.5 degrees apart, from straight to the side to
straight ahead, seen from the front corner of the car: with any other place, or turned the other way, the picture of a row of parked cars gets blurred
once the car turns (two parkings of 2027-01-01). The first 20 are not understood well enough and are left out.
"""
import math
import struct
from collections import deque

import numpy as np

WHEELBASE, STEER_RATIO, UNDERSTEER = 2.9, 16.0, 0.97
CORNER = 4.0, 0.95  # m, the radar from the middle of the rear axle: ahead, and to its side
FIRST, STEP = 20, math.radians(2.5)
OFFSETS = (3, 8, 12, 16, 20, 24, 28)
ANGLES = (np.arange(56 - FIRST) + 0.5) * STEP
MAX_RANGE = 9.0
KEEP = 28.0  # m of driving
MAX_SPEED = 25 / 3.6
CELL = 0.2
BACK, AHEAD = 22.0, 9.0  # m from the rear axle, where spaces are looked for
FACE = 1.3, 6.5  # m from the middle of the car to the row
DEEP = 2.0  # m behind the faces of the row that have to be free
HITS, PASSES = 3, 3
MIN_WIDTH, MAX_WIDTH = 2.2, 9.0
FITS = 2.3  # m, for a car of 1.89 m. Its doors need more
PAST = 3.5  # m from the middle of a space to our rear axle where the car's own parking said stop, and went straight in. One example


class Spaces:
  def __init__(self):
    self.x = self.y = self.heading = self.way = 0.0
    self.t, self.lost, self.fast = None, 0, 0.0  # lost: how often we moved without knowing how far
    self.scans = deque()  # (way, side 1 left -1 right, radar x, radar y, points as an array of x and y)
    self.parts = {1: {}, -1: {}}
    self.mark, self.mark_seen = None, 0.0  # the way at which to stop

  def move(self, t, speed, angle, yaw=None):
    """speed in m/s, negative in reverse, the steering wheel in degrees and the turning in rad/s where it is known, positive to the left"""
    if self.t is not None and 0 <= t - self.t < 0.5:
      step = speed * (t - self.t)
      turned = math.tan(math.radians(angle / STEER_RATIO)) / WHEELBASE * UNDERSTEER * step if yaw is None else yaw * (t - self.t) if step else 0.0
      self.heading += turned / 2
      self.x += math.cos(self.heading) * step
      self.y += math.sin(self.heading) * step
      self.heading += turned / 2
      self.way += abs(step)
    elif self.t is not None:
      self.scans.clear()  # nobody knows where we are now
      self.mark = None
      self.lost += max(abs(speed), self.fast) > 0.0
    self.t, self.fast = t, abs(speed)
    if abs(speed) > MAX_SPEED:
      self.scans.clear()
    while self.scans and self.way - self.scans[0][0] > KEEP:
      self.scans.popleft()

  def scan(self, side, part, data):
    """One of the eight messages of a side"""
    parts = self.parts[side]
    parts[part] = [struct.unpack_from("<H", data, offset)[0] for offset in OFFSETS]
    if part != 7 or len(parts) != 8:
      return
    distance = np.array([v for i in range(8) for v in parts[i]][FIRST:]) / 100
    parts.clear()
    if self.scans and self.scans[-1][1] == side and self.way - self.scans[-1][0] < 0.02 or \
       len(self.scans) > 1 and self.scans[-2][1] == side and self.way - self.scans[-2][0] < 0.02:
      return  # we stand
    seen = (distance > 0.3) & (distance < MAX_RANGE)
    ahead, left = CORNER[0] + distance * np.sin(ANGLES), side * (CORNER[1] + distance * np.cos(ANGLES))
    c, s = math.cos(self.heading), math.sin(self.heading)
    points = np.stack((self.x + ahead * c - left * s, self.y + ahead * s + left * c), 1)[seen]
    self.scans.append((self.way, side, self.x + CORNER[0] * c - side * CORNER[1] * s, self.y + CORNER[0] * s + side * CORNER[1] * c, points))

  def seen(self, side):
    """Radar places and points of a side as we stand now: ahead of the rear axle, and away from us to that side"""
    scans = [q for q in self.scans if q[1] == side and len(q[4])]
    if not scans:
      return None
    c, s = math.cos(self.heading), math.sin(self.heading)
    turn = np.array(((c, -s * side), (s, c * side)))
    points = (np.concatenate([q[4] for q in scans]) - (self.x, self.y)) @ turn
    radar = (np.repeat([q[2:4] for q in scans], [len(q[4]) for q in scans], axis=0) - (self.x, self.y)) @ turn
    return radar, points

  def find(self, side):
    """(face of the row, cells that are taken, spaces as [from, to]), in m ahead of the rear axle"""
    both = self.seen(side)
    if both is None:
      return None
    radar, points = both
    n = round((BACK + AHEAD) / CELL)
    cell = np.floor((points[:, 0] + BACK) / CELL).astype(int)
    near = (cell >= 0) & (cell < n) & (points[:, 1] > FACE[0]) & (points[:, 1] < FACE[1])
    depth = np.floor(points[near, 1] / CELL).astype(int)
    grid = np.zeros((n, round(FACE[1] / CELL) + 1), int)
    np.add.at(grid, (cell[near], depth), 1)
    solid = grid + np.pad(grid, ((0, 0), (0, 1)))[:, 1:] >= HITS
    first = np.where(solid.any(1), solid.argmax(1) * CELL, np.inf)
    if np.isfinite(first).sum() < 8:
      return None
    face = float(np.percentile(first[np.isfinite(first)], 30))
    taken = first < face + 1.2
    # a cell is free when the radar looked through it well behind the faces
    line = face + DEEP
    through = points[:, 1] > line
    a, b = radar[through], points[through]
    cross = a[:, 0] + (b[:, 0] - a[:, 0]) * (line - a[:, 1]) / (b[:, 1] - a[:, 1])
    k = np.floor((cross + BACK) / CELL).astype(int)
    passed = np.bincount(k[(k >= 0) & (k < n)], minlength=n)
    spaces, start = [], None
    for i in range(n):
      if taken[i]:
        if start is not None and MIN_WIDTH <= (i - start) * CELL <= MAX_WIDTH and passed[start:i].sum() >= PASSES * (i - start) / 2:
          spaces.append([round(start * CELL - BACK, 1), round(i * CELL - BACK, 1)])
        start = i + 1
    return face, taken, spaces

  def ahead(self) -> float | None:
    """How far to go to the first place to stop for a space on either side that is not behind us yet. A place that was seen stays for a while, also
    when the picture flickers"""
    seen = []
    for side in (1, -1):
      row = self.find(side)
      if row is not None:
        seen += [(q[0] + q[1]) / 2 + PAST for q in row[2] if q[1] - q[0] >= FITS]
    if self.mark is not None:
      go = self.mark - self.way
      again = [q for q in seen if abs(q - go) < 1.0]
      if again:
        self.mark, self.mark_seen = self.way + min(again, key=lambda q: abs(q - go)), self.way
      elif self.way - self.mark_seen > 2.0:
        self.mark = None
    if self.mark is None:
      seen = [q for q in seen if q > 0.8]  # not the one where we stand, after another press of the button
      if seen:
        self.mark, self.mark_seen = self.way + min(seen), self.way
    return None if self.mark is None else self.mark - self.way

  def show(self, target=None) -> dict | None:
    """The side with the space that is closest to being right for a parking backwards: taken and free as [from, to], and how far to go still"""
    best = None
    for side in (1, -1):
      row = self.find(side)
      if row is None:
        continue
      face, taken, spaces = row
      edges = np.flatnonzero(np.diff(np.concatenate(([0], taken.astype(int), [0]))))
      blocks = [[round(float(a * CELL - BACK), 1), round(float(b * CELL - BACK), 1)] for a, b in edges.reshape(-1, 2)]
      out = {"side": side, "face": round(face, 1), "taken": blocks, "free": spaces}
      fit = [q for q in spaces if q[1] - q[0] >= FITS]
      rank = math.inf
      if fit:
        space = min(fit, key=lambda q: abs((q[0] + q[1]) / 2 + PAST - (target or 0.0)))
        out |= {"best": spaces.index(space), "go": round((space[0] + space[1]) / 2 + PAST, 1)}
        rank = abs(out["go"] - (target or 0.0))
      if best is None or rank < best[0]:
        best = rank, out
    return best[1] if best else None


class SpacesFeed:
  """The same out of the serialized `can` events. The body's CAN and the radars are on bus 0 and 1, or on 1 and 0 with openpilot switched off"""
  SPEED, WHEEL, GEAR, YAW = 0xA0, 0x125, 0x35, 0x4A
  SIZES = {SPEED: 24, WHEEL: 16, GEAR: 32, YAW: 32}
  CREEPING = 0.03  # m/s, less is standing
  RADARS = {base + i: (side, i) for base, side in ((0x270, 1), (0x288, -1)) for i in range(8)}
  RAW = [a.to_bytes(4, "little") for a in RADARS]
  RAW_SPEED = SPEED.to_bytes(4, "little")

  def __init__(self):
    self.spaces = Spaces()
    self.speed = self.wheel = 0.0
    self.back = False
    self.yaw, self.still, self.stood = None, None, 0  # rad/s, what the sensor says while we stand, and for how many events
    self.wait, self.quiet = 0, 0

  def message(self, raw):
    self.wait -= 1
    self.quiet += 1  # events since the last one that was read. The speed is needed without the radars too
    if self.wait > 0 or not (any(a in raw for a in self.RAW) or self.quiet > 10 and self.RAW_SPEED in raw):
      return
    self.quiet = 0
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    radar = []
    for frame in event.can:
      address = frame.address
      if frame.src > 1:
        continue
      if address in self.RADARS:
        if len(frame.dat) == 32:
          radar.append((*self.RADARS[address], bytes(frame.dat)))
      elif address in self.SIZES and len(frame.dat) == self.SIZES[address]:
        self.body(address, bytes(frame.dat))
    if self.speed < self.CREEPING:
      self.speed, self.stood = 0.0, self.stood + 1
      if self.yaw is not None and self.stood > 20:  # the car has settled
        self.still = self.yaw if self.still is None else self.still + 0.03 * (self.yaw - self.still)
    else:
      self.stood = 0
    yaw = self.yaw - self.still if self.yaw is not None and self.still is not None else None
    self.spaces.move(event.logMonoTime / 1e9, -self.speed if self.back else self.speed, self.wheel, yaw)
    if self.speed > MAX_SPEED:
      self.wait = 20  # nothing to look for, look at the speed again soon
      return
    for q in radar:
      self.spaces.scan(*q)

  def body(self, address, data):
    if address == self.GEAR:
      self.back = data[24] & 7 == 7
    elif address == self.WHEEL:
      self.wheel = int.from_bytes(data[3:5], "little", signed=True) / 10
    elif address == self.YAW:
      self.yaw = math.radians(int.from_bytes(data[8:10], "little") * 0.005 - 163.84)
    else:
      value = int.from_bytes(data, "little")
      self.speed = sum(value >> bit & 0x3FFF for bit in (64, 80, 96, 112)) / 4 * 0.03125 / 3.6
