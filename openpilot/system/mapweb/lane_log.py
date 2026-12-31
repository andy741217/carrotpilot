"""What the car sees of the lanes, by place, to draw the roads that we drive often as they really are.

One line every few metres while the phone page is open. It stays on the C4: nothing sends it anywhere. Deleting FOLDER deletes all of it.
"""
import math
import time
from pathlib import Path

FOLDER = Path("/data/ev6_lanes")
STEP = 5.0           # m between two lines
MOVES = 1.0          # m/s, slower GPS does not know where it points
AT_ONCE = 100        # lines that are written together
MOST = 40 * 1024 ** 2  # bytes of all files, the oldest go first
FIELDS = ("time", "lat", "lon", "bearing", "speed", "lane", "left", "right", "edge", "shift", "count", "one_way", "against", "at", "road")
KINDS = {"dashed": "d", "solid": "s", "double": "w"}


class LaneLog:
  def __init__(self, folder=None, log=lambda message: None):
    self.folder, self.log = Path(folder or FOLDER), log
    self.last, self.lines, self.broken = None, [], False

  def add(self, pose, speed, lane, paint, edge, own, road):
    """pose: lat, lon, bearing (rad). lane and edge in m, paint (kind, yellow) of the left and right line, each None when not seen.
    own: the OwnRoad"""
    if speed < MOVES and len(self.lines) > 9:  # at a red light, and before the car is switched off
      self.flush()
    if self.broken or speed < MOVES or (lane is None and paint[0] is None and paint[1] is None):
      return
    if self.last is not None:
      north = math.radians(pose[0] - self.last[0]) * 6378137.0
      east = math.radians(pose[1] - self.last[1]) * 6378137.0 * math.cos(math.radians(pose[0]))
      if math.hypot(north, east) < STEP:
        return
    self.last = pose[0], pose[1]

    def show(value, digits):
      return "" if value is None else f"{value:.{digits}f}"
    count, one_way, against, at = own.seen or ("", "", "", None)
    sides = ["" if p is None else KINDS[p[0]] + ("y" if p[1] else "") for p in paint]
    clock = time.time()  # noqa: TID251  # the day, not how long
    self.lines.append(",".join((f"{clock:.1f}", f"{pose[0]:.7f}", f"{pose[1]:.7f}", f"{pose[2]:.3f}", f"{speed:.1f}", show(lane, 2), *sides,
                                show(edge, 1), f"{own.shift:.2f}", str(count), str(one_way), str(against), show(at, 2),
                                road.replace(",", " ").replace("\n", " "))))
    if len(self.lines) >= AT_ONCE:
      self.flush()

  def flush(self):
    if not self.lines:
      return
    try:
      self.folder.mkdir(parents=True, exist_ok=True)
      path = self.folder / time.strftime("%Y%m%d.csv")
      new = not path.exists()
      with path.open("a") as f:
        f.write((",".join(FIELDS) + "\n" if new else "") + "\n".join(self.lines) + "\n")
      if new:
        files = sorted(self.folder.glob("*.csv"))
        while len(files) > 1 and sum(p.stat().st_size for p in files) > MOST:
          files.pop(0).unlink()
    except OSError as e:
      self.broken = True
      self.log(f"mapweb lane log: {e!r}")
    self.lines = []
