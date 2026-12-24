import os
import time
from pathlib import Path

TOKEN_FILE = Path("/data/ev6_mapbox_token")  # the one of the phone map


def mapbox_token():
  try:
    return os.environ.get("MAPBOX_TOKEN") or TOKEN_FILE.read_text().strip() or None
  except OSError:
    return None


def latest_gps_source(sm) -> str | None:
  """The service with the freshest usable GPS fix, or None."""
  now = time.monotonic()
  sources = [s for s in ('gpsLocation', 'gpsLocationExternal')
             if sm.valid[s] and sm[s].hasFix and 0 <= now - sm.recv_time[s] < 2]
  return max(sources, key=lambda s: sm.logMonoTime[s]) if sources else None
