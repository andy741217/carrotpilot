"""Loads the map tiles of the route in a thread, for mapsd."""
import threading
import time

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.renderer import EARTH_CIRCUMFERENCE, MapRenderer, mercator
from openpilot.selfdrive.navigation.tiles import ArchiveChanged, open_archive

AHEAD_M = 1000.
ROADS_M = 700.  # tiles are loaded this far around the route
SECTION_M, TILE_STEP_M = 5000., 200.  # the tiles are loaded in sections of the route
LOAD_AHEAD_M = 100e3  # this far ahead: well inside the 64 MB cache, and enough for a stretch without network
RETURN_M = 5000.  # a map that was gone comes back only with this much more of the route loaded, so a weak network does not turn it on and off
RETRY_SECONDS = 2  # a weak network can be there for a few seconds only


def tiles_around(spot, zoom, distance=ROADS_M):
  """The map tiles within so many meters of a (longitude, latitude)."""
  origin, reach = mercator(np.array([spot]))[0], distance / (EARTH_CIRCUMFERENCE * np.cos(np.radians(spot[1])))
  count = 1 << zoom
  low, high = (np.floor((origin + d * reach) * count).astype(int).tolist() for d in (-1, 1))
  return [(x % count, y) for x in range(low[0], high[0] + 1) for y in range(low[1], high[1] + 1)]


class TileLoader:
  """Loads the tiles along the route in a thread, nearest first, so mapsd never waits for the network. It tries again until it
  works; a place whose tiles are not all there has no map."""
  def __init__(self):
    self.renderer = None
    self.job: tuple = (None, set())  # (the route's tracker, the loaded sections)
    self.in_use = False
    self.failing = False

  def start(self):
    threading.Thread(target=self._run, daemon=True).start()
    return self

  def set_route(self, tracker):
    self.job = tracker, set()

  def restart(self):
    """After an error with the tiles: a new reader, and the sections are checked again."""
    self.renderer = None
    self.job = self.job[0], set()

  def renderer_at(self, s):
    """The renderer when the tiles around s meters along the route are loaded, else None."""
    tracker, done = self.job
    if tracker is None:
      return None
    end = min(s + AHEAD_M + (0. if self.in_use else RETURN_M), tracker.distance[-1])
    loaded = set(range(int(max(0., s - AHEAD_M) // SECTION_M), int(end // SECTION_M) + 1)) <= done
    self.in_use = loaded and self.renderer is not None
    return self.renderer if loaded else None

  def _tiles(self, spots, distance=ROADS_M + TILE_STEP_M):
    """TILE_STEP_M more: the car is between two spots most of the time"""
    if self.renderer is None:
      self.renderer = MapRenderer(open_archive())
    zoom = self.renderer.zoom
    return {(zoom, x, y) for spot in spots for x, y in tiles_around(spot, zoom, distance)}

  def _load(self, tiles):
    renderer = self.renderer
    renderer.archive.prefetch(tiles)
    self.failing = False

  def _next(self):
    tracker, done = self.job
    if tracker is None or not np.isfinite(tracker.progress):
      return None
    start, end = max(0., tracker.progress - AHEAD_M), min(tracker.distance[-1], tracker.progress + LOAD_AHEAD_M)
    return next(((tracker, done, k) for k in range(int(start // SECTION_M), int(end // SECTION_M) + 1) if k not in done), None)

  def step(self):
    """Load one section. True when there may be more to do now."""
    job = self._next()
    if job is None:
      return False
    tracker, done, k = job
    s = np.append(np.arange(k * SECTION_M, (k + 1) * SECTION_M, TILE_STEP_M), (k + 1) * SECTION_M)
    spots = np.column_stack([np.interp(s, tracker.distance, tracker.route[:, axis]) for axis in (0, 1)])
    self._load(self._tiles(spots))
    done.add(k)
    return True

  def failed(self, error):
    if not self.failing:  # its text has no place and no address, see tiles.py
      cloudlog.error(f"mapsd: map tiles failed: {type(error).__name__}: {error}")
    self.failing = True
    # without network the loaded sections stay in use, any other error needs a new reader
    if isinstance(error, ArchiveChanged) or not isinstance(error, OSError):
      self.restart()

  def _run(self):
    while True:
      try:
        more = self.step()
      except Exception as e:
        self.failed(e)
        time.sleep(RETRY_SECONDS)
        continue
      if not more:
        time.sleep(.2)
