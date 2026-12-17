"""Track corner radar positions for the onroad display."""
import math
from dataclasses import dataclass


CORNER_SOURCES = ("corner180", "corner235", "corner430")
TRACK_LIFETIME = 0.20
INTERPOLATION_TIME = 0.10


@dataclass
class CornerTrack:
  number: int
  start_d: float
  start_y: float
  target_d: float
  target_y: float
  updated: float
  seen: float

  def position(self, now):
    t = min(1.0, max(0.0, (now - self.updated) / INTERPOLATION_TIME))
    return (self.start_d + t * (self.target_d - self.start_d),
            self.start_y + t * (self.target_y - self.start_y))


class CornerRadarTracker:
  def __init__(self):
    self.tracks = {}
    self.next_number = 1

  def clear(self):
    self.tracks.clear()

  def update(self, points, now):
    for point in points:
      source = str(point.radarSource)
      if source not in CORNER_SOURCES:
        continue
      d, y = float(point.dRel), float(point.yRel)
      if not math.isfinite(d) or not math.isfinite(y) or not (2.0 <= d <= 80.0 and 1.8 <= abs(y) <= 6.0):
        continue
      key = (source, int(point.trackId))
      track = self.tracks.get(key)
      if track is None or now - track.seen > TRACK_LIFETIME:
        self.tracks[key] = CornerTrack(self.next_number, d, y, d, y, now, now)
        self.next_number += 1
      else:
        old_d, old_y = track.position(now)
        if abs(d - old_d) > 5.0 or abs(y - old_y) > 2.0:
          old_d, old_y = d, y
        track.start_d, track.start_y = old_d, old_y
        track.target_d, track.target_y = d, y
        track.updated = track.seen = now
    self._expire(now)

  def _expire(self, now):
    for key in list(self.tracks):
      if now - self.tracks[key].seen >= TRACK_LIFETIME:
        del self.tracks[key]

  def visible(self, now):
    self._expire(now)
    sides = {"L": [], "R": []}
    for track in self.tracks.values():
      d, y = track.position(now)
      side = "L" if y > 0 else "R"
      alpha = min(1.0, max(0.0, (TRACK_LIFETIME - (now - track.seen)) / 0.10))
      sides[side].append((d, y, track.number, alpha))
    return [(side, *item) for side, items in sides.items() for item in sorted(items)[:4]]
