"""Replace the point lists of a RadarData message, and keep a car that cuts in on the instrument cluster."""
import math
from collections import deque
from types import SimpleNamespace

from opendbc.car import structs


def with_points(radar_data: structs.RadarDataT, points, display_points) -> structs.RadarDataT:
  """A new message holding these points.

  Assigning a list built from a message's own points back to the same message blanks them:
  every kept point then reads trackId 0, dRel 0, a car touching the bumper.
  """
  result = structs.RadarData()
  result.errors = radar_data.errors
  result.points = list(points)
  result.displayPoints = list(display_points)
  return result


class CutInHold:
  """Keeps the icon of a car beside us until the cluster shows it as the car ahead. Display only.

  The cluster has two separate pictures: the cars beside us, 1.4 to 6.3 m from our middle (fill_ev6_cluster_corner_targets), and the car ahead,
  once openpilot has had it as the lead for half a second (LeadDataCarController). In between a car that cut in was not shown at all.
  """
  INNER, OUTER = 1.4, 6.3   # m to the side, where the cluster takes cars beside us
  SHOWN_AT = 1.5            # m to the side of the kept icon, the nearest that is taken for sure
  FAR = 60.0                # m ahead
  CLOSE_IN = 2.3            # m to the side, a car that is lost further out did not cut in
  COMING = 0.25             # m nearer to our middle within LOOK
  LOOK = (0.35, 1.0)        # s
  SAME = 4.0                # m ahead, between two measurements of one car
  SAME_LEAD = 8.0           # m, the lead is measured another way
  LEAD = 0.25               # s that it has been the lead. The cluster lets go 0.3 s later, the car ahead appears after 0.5 s
  UNSEEN, LONGEST = 1.0, 3.0  # s

  def __init__(self):
    self.clear()

  def clear(self):
    self.tracks = {}  # key -> dict(t, d, v, ys, side) of the cars beside us
    self.holds = {}   # side -> dict(d, v, id, since, seen, t)
    self.lead_since = None

  def _beside(self, point):
    source = str(point.radarSource)
    known = source == "rearScan" or (source in ("corner180", "corner235", "corner430") and point.trackId >= 1000)
    return known and point.measured and 0.3 < point.dRel <= self.FAR and self.INNER <= abs(point.yRel) <= self.OUTER

  def update(self, points, raw, lead, now):
    """points: for the cluster. raw: all that the radars see. lead: distance of openpilot's lead or None. Returns points, with the kept ones"""
    self.lead_since = None if lead is None else now if self.lead_since is None else self.lead_since
    is_lead = lead is not None and now - self.lead_since >= self.LEAD
    beside = {(str(p.radarSource), int(p.trackId)): p for p in points if self._beside(p)}

    for key, p in beside.items():
      side = 1 if p.yRel > 0 else -1
      track = self.tracks.get(key)
      if track is None or track["side"] != side or abs(track["d"] - p.dRel) > self.SAME:
        track = self.tracks[key] = {"ys": deque(), "side": side}
      speed = float(getattr(p, "vRel", 0.0) or 0.0)
      track.update(t=now, d=float(p.dRel), v=speed if math.isfinite(speed) else 0.0)
      track["ys"].append((now, abs(p.yRel)))
      while now - track["ys"][0][0] > self.LOOK[1]:
        track["ys"].popleft()

    for key in [k for k in self.tracks if k not in beside]:
      track = self.tracks.pop(key)
      ys, side = track["ys"], track["side"]
      if side in self.holds or ys[-1][1] > self.CLOSE_IN or now - ys[0][0] < self.LOOK[0] or ys[0][1] - ys[-1][1] < self.COMING:
        continue
      self.holds[side] = {"d": track["d"], "v": track["v"], "id": max(key[1], 1000), "since": now, "seen": now, "t": now}

    kept = []
    for side, hold in list(self.holds.items()):
      hold["d"] += hold["v"] * min(max(now - hold["t"], 0.0), 0.1)
      ahead = [p for p in raw if p.measured and abs(p.yRel) < self.SHOWN_AT and abs(p.dRel - hold["d"]) < self.SAME]
      if ahead:
        p = min(ahead, key=lambda p: abs(p.dRel - hold["d"]))
        hold["d"] += (p.dRel - hold["d"]) * min(max(now - hold["t"], 0.0) / 0.15, 1.0)
        hold["v"], hold["seen"] = float(p.vRel) if math.isfinite(p.vRel) else hold["v"], now
      hold["t"] = now
      again = any(p.yRel * side > 0 and abs(p.dRel - hold["d"]) < self.SAME for p in beside.values())
      if (again or (is_lead and abs(lead - hold["d"]) < self.SAME_LEAD) or not 0.3 < hold["d"] <= self.FAR or
          now - hold["seen"] > self.UNSEEN or now - hold["since"] > self.LONGEST):
        del self.holds[side]
        continue
      kept.append(SimpleNamespace(radarSource="corner430", trackId=hold["id"], dRel=hold["d"], yRel=side * self.SHOWN_AT, vRel=hold["v"], measured=True))
    return tuple(points) + tuple(kept)
