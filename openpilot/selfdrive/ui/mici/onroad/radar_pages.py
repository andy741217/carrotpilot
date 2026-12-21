"""EV6 display-only radar pages. Coordinates are relative to the front bumper."""
import math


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
    self.candidates = {}

  def samples(self, now_ns):
    def value(addr):
      stamp, raw = self.candidates.get(addr, (-1, 2047))
      if 0 <= now_ns - stamp < 250_000_000 and raw != 2047:
        return f"{raw / 10:.1f}"
      return "--"
    return value(0x241), value(0x279)

  def observe(self, event):
    if event.valid:
      for frame in event.can:
        address = frame.address
        if address in (0x241, 0x279) and frame.src == 1 and len(frame.dat) == 24:
          data = frame.dat
          self.candidates[address] = event.logMonoTime, data[8] | ((data[9] & 7) << 8)
        if address in self.sizes and frame.src < 128 and len(frame.dat) == self.sizes[address]:
          self.last_seen[address] = event.logMonoTime

  def label(self, now_ns):
    def status(address):
      age = now_ns - self.last_seen.get(address, -1_000_000_000)
      return "RX" if 0 <= age < 1_000_000_000 else "--"

    return f"SPAS   165 {status(0x165)}    16A {status(0x16A)}"


def road_segments(model, camera_to_bumper):
  """Clip model polylines to the 80 m radar view. Radar lateral coordinates are left-positive."""
  curves = [(model.position, True)]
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
          lo, hi = max(0.0, -d / dx), min(1.0, (80 - d) / dx)
          # Leave a small margin for the stroke so curves cannot spill into the camera.
          if dy:
            a, b = (-8.4 - lat) / dy, (8.4 - lat) / dy
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
          elif abs(lat) > 8.4:
            hi = 0
          if lo < hi:
            yield is_path, (d + dx * lo, lat + dy * lo), (d + dx * hi, lat + dy * hi)
      previous = point
