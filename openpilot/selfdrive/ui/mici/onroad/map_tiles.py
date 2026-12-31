"""Road geometry around the car from the offline tiles mapd has downloaded. Read only, no network."""
import math
import os
import struct
import subprocess
import sys
import threading
from collections import OrderedDict
from pathlib import Path
from typing import NamedTuple

import numpy as np

TILE = 0.25        # degrees per file
GROUP = 2          # degrees per directory
RADIUS = 230.0     # m of road kept around the car
REBUILD = 50.0     # m driven before the roads are gathered again
SPACING = 12.0     # m between ribbon points, so far points can be dropped without clipping
MAX_TILES = 2      # unpacked tiles kept in memory
EARTH = 6378137.0
LANE = 3.2

# mapd's HighwayClass order. Older tiles do not carry a class.
CLASS_LANES = {1: 4, 2: 1, 3: 4, 4: 1, 5: 4, 6: 1, 7: 3, 8: 1, 9: 2, 10: 1, 11: 2, 12: 2, 13: 1}
ONE_WAY_LANES = {1: 3, 3: 2, 5: 2, 7: 2}  # one carriageway of a divided road, otherwise a single lane
SHOULDER = 1.8  # m beyond the lanes on each side. Tainan main roads: model road edges about 5 m from the center of 2 lanes
MINOR_SHOULDER = 1.0
NARROW_SHOULDER = 0.4  # a road of some 4 m without a line in its middle
PARTED = 0.9  # m between the two directions of a road with two lanes or more each
MAX_MEDIAN = 9.0  # m between the two directions of a divided road that are drawn as one surface
OVERLAP = 1.5  # m each road runs past its ends, closing the wedge where two meet at an angle


class Roads(NamedTuple):
  lat: float               # origin of the metric east / north frame
  lon: float
  left: np.ndarray         # (n, 2) ribbon edges, east / north
  right: np.ndarray
  center: np.ndarray
  half: np.ndarray         # (n,) half widths
  spans: list[tuple[int, int]]  # one slice per road
  kinds: list[tuple[int, int, bool]] = []  # for each of them: how many lanes, its class, one way


def tile_path(root: Path, lat: float, lon: float) -> Path:
  a, b = math.floor(lat / TILE) * TILE, math.floor(lon / TILE) * TILE
  group = Path(str(math.floor(a / GROUP) * GROUP)) / str(math.floor(b / GROUP) * GROUP)
  return root / group / f"{a:.6f}_{b:.6f}_{a + TILE:.6f}_{b + TILE:.6f}"


def unpack(data: bytes) -> bytes:
  """One flat segment, so records can be addressed without following far pointers."""
  import capnp
  capnp.remove_import_hook()
  schema = capnp.load(str(Path(__file__).with_name("mapd_offline.capnp")))
  reader = schema.Offline.from_bytes_packed(data, traversal_limit_in_words=1 << 40)
  flat = reader.as_builder(num_first_segment_words=reader.total_size.word_count + 16).to_bytes()
  if struct.unpack_from("<I", flat, 0)[0] != 0:
    raise ValueError("map tile did not flatten to one segment")
  return flat[8:]


def unpack_file(path: Path) -> bytes:
  """Unpack in a process of its own: capnp aborts on a truncated file, and holds the GIL for the whole tile."""
  done = subprocess.run([sys.executable, "-I", __file__, str(path)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=30)
  if done.returncode or not done.stdout:
    raise ValueError(f"{path.name} is damaged")
  return done.stdout


def main():
  # The UI may run with realtime priority, which children inherit
  if hasattr(os, "sched_setscheduler"):
    try:
      os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      os.nice(10)
    except OSError:
      pass
  sys.stdout.buffer.write(unpack(Path(sys.argv[1]).read_bytes()))


class Tile:
  """Ways of one tile as strided views over the message."""
  def __init__(self, data: bytes):
    self.data = data
    root, = struct.unpack_from("<Q", data, 0)
    offset, data_words = (root & 0xffffffff) >> 2, root >> 32 & 0xffff
    pointer = 8 * (1 + offset + data_words)
    self.count = 0
    ways = struct.unpack_from("<Q", data, pointer)[0]
    if not ways:
      return
    tag, start = self._composite(pointer, ways)
    self.count, self.data_words, self.words = tag >> 2 & 0x3fffffff, tag >> 32 & 0xffff, (tag >> 32 & 0xffff) + (tag >> 48)
    self.start = start
    if self.count and self.data_words < 9:
      raise ValueError("unexpected way record")
    raw = np.frombuffer(data, dtype="<u8", offset=start, count=self.count * self.words).reshape(self.count, self.words)
    self.boxes = raw[:, 1:5].view("<f8")  # min lat, min lon, max lat, max lon
    self.flags = raw[:, 5]
    self.nodes = raw[:, self.data_words + 2]

  @staticmethod
  def _signed(pointer: int) -> int:
    value = pointer & 0xffffffff
    return (value - (1 << 32) if value >> 31 else value) >> 2

  def _composite(self, at: int, pointer: int) -> tuple[int, int]:
    if pointer & 3 != 1 or pointer >> 32 & 7 != 7:
      raise ValueError("expected a list of structs")
    target = at + 8 + 8 * self._signed(pointer)
    return struct.unpack_from("<Q", self.data, target)[0], target + 8

  def near(self, lat: float, lon: float, dlat: float, dlon: float):
    """(lat / lon nodes, lanes, highway class, one way) of every way whose box touches the window."""
    if not self.count:
      return
    b = self.boxes
    hit = (b[:, 0] <= lat + dlat) & (b[:, 2] >= lat - dlat) & (b[:, 1] <= lon + dlon) & (b[:, 3] >= lon - dlon)
    for i in np.flatnonzero(hit):
      pointer = int(self.nodes[i])
      if not pointer:
        continue
      at = self.start + 8 * (int(i) * self.words + self.data_words + 2)
      tag, start = self._composite(at, pointer)
      count = tag >> 2 & 0x3fffffff
      if tag >> 32 != 2 or count < 2:  # two doubles, no pointers
        continue
      flags = int(self.flags[i])
      yield np.frombuffer(self.data, dtype="<f8", offset=start, count=count * 2).reshape(count, 2), flags & 0xff, flags >> 16 & 0xffff, bool(flags >> 8 & 1)


def ribbon(points: np.ndarray, half: float) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
  """Center line resampled to SPACING with its two mitred edges."""
  steps = np.hypot(*np.diff(points, axis=0).T)
  keep = np.concatenate(([True], steps > 0.05))
  points = points[keep]
  if len(points) < 2:
    return None
  first, last = points[0] - points[1], points[-1] - points[-2]
  points = np.vstack((points[0] + first / np.hypot(*first) * OVERLAP, points[1:-1], points[-1] + last / np.hypot(*last) * OVERLAP))
  s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
  at = np.union1d(s, np.arange(0.0, s[-1], SPACING))
  points = np.column_stack((np.interp(at, s, points[:, 0]), np.interp(at, s, points[:, 1])))
  heading = np.diff(points, axis=0)
  length = np.hypot(heading[:, 0], heading[:, 1])
  good = length > 1e-6
  if not good.all():
    points = points[np.concatenate(([True], good))]
    heading, length = heading[good], length[good]
  heading = heading / length[:, None]
  normal = np.column_stack((-heading[:, 1], heading[:, 0]))
  joint = np.vstack((normal[:1], normal[:-1] + normal[1:], normal[-1:]))
  joint /= np.maximum(np.hypot(joint[:, 0], joint[:, 1]), 1e-3)[:, None]
  cosine = np.concatenate(([1.0], np.sum(joint[1:-1] * normal[1:], axis=1), [1.0]))
  offset = joint * (half / np.maximum(cosine, 0.6))[:, None]
  return points, points + offset, points - offset


def close_medians(center, left, half, one_way):
  """Move the left edge of one-way roads to the middle of the gap to oncoming traffic. The map has no medians, only the gap."""
  pick = np.flatnonzero(one_way)
  if len(pick) < 2:
    return left
  p, h = center[pick], half[pick]
  normal = left[pick] - p
  normal /= np.maximum(np.hypot(normal[:, 0], normal[:, 1]), 1e-6)[:, None]
  tangent = np.column_stack((normal[:, 1], -normal[:, 0]))
  dx, dy = p[None, :, 0] - p[:, None, 0], p[None, :, 1] - p[:, None, 1]
  along = np.abs(dx * tangent[:, :1] + dy * tangent[:, 1:])
  aside = dx * normal[:, :1] + dy * normal[:, 1:]
  gap = aside - h[:, None] - h[None, :]
  gap[(along > SPACING * 0.75) | (aside <= 0) | (tangent @ tangent.T > -0.9)] = np.inf
  gap = gap.min(axis=1)
  near = (gap > 0) & (gap < MAX_MEDIAN)
  left = left.copy()
  left[pick[near]] += normal[near] * (gap[near] / 2 + 0.4)[:, None]
  return left


def half_width(count: int, kind: int, one_way: bool) -> float:
  shoulder = NARROW_SHOULDER if count < 2 and not one_way else SHOULDER if 1 <= kind <= 9 else MINOR_SHOULDER
  return count * LANE / 2 + shoulder + (PARTED / 2 if count >= 4 and not one_way else 0.0)


def gather(tiles, lat: float, lon: float, radius: float = RADIUS) -> Roads:
  north = math.radians(1) * EARTH
  east = north * math.cos(math.radians(lat))
  center, left, right, half, single, spans, kinds, seen = [], [], [], [], [], [], [], set()
  total = 0
  for tile in tiles:
    for nodes, lanes, kind, one_way in tile.near(lat, lon, radius / north, radius / east):
      key = nodes.tobytes()
      if key in seen:  # ways crossing a border are in both tiles
        continue
      seen.add(key)
      guess = ONE_WAY_LANES.get(kind, 1) if one_way else CLASS_LANES.get(kind, 2)
      count = min(lanes, 8) or guess
      width = half_width(count, kind, one_way)
      points = np.column_stack(((nodes[:, 1] - lon) * east, (nodes[:, 0] - lat) * north))
      if not (np.abs(points) < 1e5).all():  # damaged: also catches NaN
        continue
      shape = ribbon(points, width)
      if shape is None:
        continue
      inside = np.flatnonzero(np.hypot(shape[0][:, 0], shape[0][:, 1]) < radius)
      if len(inside) < 2:
        continue
      for run in np.split(inside, np.flatnonzero(np.diff(inside) > 1) + 1):
        if len(run) < 2:
          continue
        cut = slice(run[0], run[-1] + 1)
        center.append(shape[0][cut])
        left.append(shape[1][cut])
        right.append(shape[2][cut])
        half.append(np.full(len(run), width))
        single.append(np.full(len(run), one_way))
        spans.append((total, total + len(run)))
        kinds.append((count, kind, one_way))
        total += len(run)
  if not spans:
    empty = np.empty((0, 2))
    return Roads(lat, lon, empty, empty, empty, np.empty(0), [])
  middle, width = np.vstack(center), np.concatenate(half)
  edge = close_medians(middle, np.vstack(left), width, np.concatenate(single))
  return Roads(lat, lon, edge, np.vstack(right), middle, width, spans, kinds)


class RoadLoader:
  """Reads tiles on a thread. The UI only ever swaps in a finished result."""
  def __init__(self, root: Path, log=lambda message: None):
    self.root = Path(root)
    self.log = log
    self.roads: Roads | None = None
    self.status = "WAIT"
    self._tiles: OrderedDict[Path, Tile | None] = OrderedDict()
    self._busy = False
    self._center: tuple[float, float] | None = None

  def update(self, lat: float, lon: float):
    if self._busy or not (math.isfinite(lat) and math.isfinite(lon)):
      return
    if self._center is not None:
      a, b = self._center
      north = math.radians(1) * EARTH
      if math.hypot((lat - a) * north, (lon - b) * north * math.cos(math.radians(lat))) < REBUILD:
        return
    self._busy, self._center = True, (lat, lon)
    threading.Thread(target=self._work, args=(lat, lon), daemon=True).start()

  def _work(self, lat, lon):
    try:
      self.load(lat, lon)
    except Exception as e:  # a missing or damaged tile must never reach the UI
      self.roads, self.status = None, "ERROR"
      self.log(f"offline map: {e!r}")
    finally:
      self._busy = False

  def load(self, lat, lon):
    # A tile holds every way touching it with a margin of 0.01 degrees, so the car's own tile is enough.
    path = tile_path(self.root, lat, lon)
    if path not in self._tiles:
      self._tiles[path] = Tile(unpack_file(path)) if path.is_file() else None
      while len(self._tiles) > MAX_TILES:
        self._tiles.popitem(last=False)
    self._tiles.move_to_end(path)
    tile = self._tiles[path]
    if tile is None:
      self.roads, self.status = None, "NO TILE"
      return
    self.roads, self.status = gather([tile], lat, lon), "OK"


if __name__ == "__main__":
  main()
