"""EV6 display-only radar pages. Coordinates are relative to the front bumper."""
import math
from openpilot.system.manager.ev6_research.radar_interface import BASES, TTL, read_points
from collections import deque

from openpilot.system.manager.ev6_research.decoder import CORNERS, SideEntry, decode


class RadarPages:
  def __init__(self):
    self.selected = 0
    self.reverse = False
    self.until = 0.0
    self.automatic = False
    self.can_zoom = False

  def update(self, gear, speed, now):
    self.can_zoom = math.isfinite(speed) and abs(speed) <= 10 / 3.6 and gear in ("drive", "reverse")
    if not self.can_zoom:
      self.until = 0.0
      self.selected = 0
    elif self.reverse and gear == "drive":
      self.until = now + 5.0
    if gear == "reverse":
      self.selected = 0
    self.reverse = self.can_zoom and gear == "reverse"
    self.automatic = self.can_zoom and (self.reverse or now < self.until)
    return 1 if self.automatic else self.selected

  def move(self, step):
    if self.can_zoom and not self.automatic:
      self.selected = (self.selected + step) % 2


def radar_rows(radar):
  # The two lists often contain identical objects. Track IDs are local to a source.
  points = {(str(p.radarSource), p.trackId): p for group in (radar.points, getattr(radar, "displayPoints", ())) for p in group}
  return [p for p in points.values() if math.isfinite(p.dRel) and math.isfinite(p.yRel)]


def lead_source(lead):
  if not lead or not lead.present or not math.isfinite(lead.dRel) or lead.dRel <= 0 or not math.isfinite(lead.yRel):
    return None
  if lead.radar:
    return "FUSION" if lead.modelProb > 0.5 else "RADAR"
  return "VISION" if lead.modelProb > 0.5 else None


def arc_points(angle, ratio, wheelbase, width):
  """Approximate rear axle bicycle model. Left-positive steering and lateral position."""
  if not all(math.isfinite(x) for x in (angle, ratio, wheelbase, width)) or ratio < 5 or wheelbase < 1 or width < 1:
    return []
  curvature = math.tan(math.radians(angle / ratio)) / wheelbase
  paths = []
  for side in (-width / 2, width / 2):
    line = []
    for i in range(21):
      s = -i / 4
      a = curvature * s
      dx = math.sin(a) / curvature if abs(curvature) > 1e-6 else s
      dy = (1 - math.cos(a)) / curvature if abs(curvature) > 1e-6 else 0
      line.append((dx - side * math.sin(a), dy + side * math.cos(a)))
    paths.append(line)
  return paths


class SpasMonitor:
  """Read-only CAN presence check. RX does not imply usable parking information."""
  sizes = {0x165: 24, 0x16A: 32}

  def __init__(self):
    self.last_seen = {}
    self.probe_seen = {}
    self.entry = SideEntry()
    self.mark = None
    self.xy_test = {}
    self.bcw = None
    self.sectors = [deque(maxlen=512), deque(maxlen=512)]

  # Unidentified Bus 1 traffic. A fresh ID is not a detected object.
  groups = (range(0x1b6, 0x1ba), (0x1fb,), range(0x2bb, 0x2bf))
  probes = frozenset().union(*groups)

  # Mirror ev6_sectors.dbc. No range calibration or object identity implied.
  sector_ids = {base + i: side for side, base in enumerate((0x270, 0x288)) for i in range(8)}
  offsets = (3, 8, 12, 16, 20, 24, 28)

  def activity(self, now_ns):
    result = []
    for queue in self.sectors:
      while queue and queue[0][0] < now_ns - 1_500_000_000:
        queue.popleft()
      fresh = {addr for t, addr, _ in queue if 0 <= now_ns - t < 250_000_000}
      if len(fresh) == 8 and len(queue) >= 216 and queue[-1][0] <= now_ns:
        rate = sum(n for _, _, n in queue) / (7 * len(queue))
        result.append(f"{rate:.0%}")
      else:
        result.append("--")
    return tuple(result)

  def samples(self, now_ns):
    recent = self.mark[1] if self.mark and 0 <= now_ns - self.mark[0] < 2_000_000_000 else ""
    return tuple(sum(addr in self.probe_seen and 0 <= now_ns - self.probe_seen[addr] < 250_000_000
                     for addr in group) for group in self.groups) + (recent,) + self.activity(now_ns) + self.rear_markers(now_ns)

  def observe_xy(self, payload):
    self.xy_test = read_points(payload)

  def test_points(self, now_ns):
    return tuple(tuple(point for a, (t, point) in sorted(self.xy_test.items())
                       if base <= a < base + 8 and 0 <= now_ns - t < TTL) for base in BASES)

  def rear_markers(self, now_ns):
    # BCW changes the symbol on its side only. XY freshness controls visibility.
    active = self.bcw[1:] if self.bcw and 0 <= now_ns - self.bcw[0] < 150_000_000 else (False, False)
    return tuple(tuple((d, lat, active[i]) for d, lat in group)
                 for i, group in enumerate(self.test_points(now_ns)))

  def observe(self, event):
    if event.valid:
      for frame in event.can:
        address = frame.address
        if address == 0x1ba and frame.src == 0:
          self.bcw = None
          if len(frame.dat) == 24:
            flags = next(decode(0, address, frame.dat))
            self.bcw = event.logMonoTime, bool(flags["left"]), bool(flags["right"])
        if address in self.sector_ids and frame.src == 1 and len(frame.dat) == 32:
          data = frame.dat
          hits = sum(int.from_bytes(data[i:i+2], "little") < 500 for i in self.offsets)
          self.sectors[self.sector_ids[address]].append((event.logMonoTime, address, hits))
        if address in CORNERS and frame.src == 1:
          for row in decode(1, address, frame.dat):
            marker = self.entry.observe(event.logMonoTime, row)
            if marker:
              self.mark = event.logMonoTime, marker[-1]
        if address in self.probes and frame.src == 1 and len(frame.dat) == 32:
          self.probe_seen[address] = event.logMonoTime
        if address in self.sizes and frame.src < 128 and len(frame.dat) == self.sizes[address]:
          self.last_seen[address] = event.logMonoTime

  def label(self, now_ns):
    def status(address):
      age = now_ns - self.last_seen.get(address, -1_000_000_000)
      return "RX" if 0 <= age < 1_000_000_000 else "--"

    return f"SPAS   165 {status(0x165)}    16A {status(0x16A)}"


def road_segments(model, camera_to_bumper, limit=80, bev=False):
  """Clip model polylines to the radar view. Radar lateral coordinates are left-positive."""
  curves = [] if bev else [(model.position, True)]
  if bev:
    curves.extend((edge, True) for edge in model.roadEdges)
  curves.extend((lane, False) for lane, prob in zip(model.laneLines, model.laneLineProbs, strict=False) if prob >= 0.5)
  for curve, is_path in curves:
    previous = None
    for x, y in zip(curve.x, curve.y, strict=False):
      if not (math.isfinite(x) and math.isfinite(y)):
        previous = None
        continue
      point = (x - camera_to_bumper, -y)
      if previous is not None:
        d, lat = previous
        dx, dy = point[0] - d, point[1] - lat
        if dx > 0:
          lo, hi = max(0.0, -d / dx), min(1.0, (limit - d) / dx)
          # Leave a small margin for the stroke so curves cannot spill into the camera.
          if dy:
            a, b = (-8.4 - lat) / dy, (8.4 - lat) / dy
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
          elif abs(lat) > 8.4:
            hi = 0
          if lo < hi:
            yield is_path, (d + dx * lo, lat + dy * lo), (d + dx * hi, lat + dy * hi)
      previous = point


# Side tracks near the bumper only. Never extrapolate past zero.
def side_speed(points, sign):
  side = [p for p in points if str(p.radarSource) == "corner180" and 0 <= p.dRel <= 0.2
          and 1.4 <= sign * p.yRel <= 4.5 and math.isfinite(p.vRel)]
  return f"{min(side, key=lambda p: abs(p.yRel)).vRel:+.1f}" if side else "--"


class BevMap:
  """Local panel coordinates. Keep icons outside the header, labels and footer."""
  def __init__(self, w, h):
    self.cx = w // 2
    self.sy = (h - 42) / 155
    self.cy = 25 + round(95 * self.sy)
    self.sx = (self.cx - 10) / 9

  def xy(self, d, lat):
    # Keep the central lanes wide, compress the periphery without stacking dots at the edge.
    offset = min(abs(lat), 6) * self.sx
    offset += max(0, abs(lat) - 6) * (self.cx - 10 - 6 * self.sx) / 19
    return self.cx - round(math.copysign(offset, lat)), self.cy - round(d * self.sy)


def passing_side(points, entry):
  """Corroborate recent side entry with a measured, advancing corner track."""
  if entry not in ("L", "R"):
    return None
  sign = 1 if entry == "L" else -1
  for p in points:
    if (str(p.radarSource) == "corner180" and p.measured and p.trackId >= 1000
        and 0.2 < p.dRel <= 12 and 1.4 <= sign * p.yRel <= 4.5 and 0.5 < p.vRel <= 45):
      return entry
  return None
