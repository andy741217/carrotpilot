"""Isolated EV6 display experiment. No car interface or radarTracks publisher.

card.py may read the published rear_tracks and pass BCW-confirmed candidates
(rear_cluster_points) to the OEM cluster LR/RR slots; nothing here sends CAN.
"""
import json
import math
import os
import struct
from types import SimpleNamespace
from openpilot.system.manager.ev6_research.handoff import Handoff, NEAR
from openpilot.system.manager.ev6_research.rear_track import TTL
from openpilot.system.manager.ev6_research.sector_geometry import project_sector

SERVICE = "customReservedRawData0"
TAG = "EV6_XY_V1"
BASES = (0x270, 0x288)
SIDES = {base + i: side for base, side in zip(BASES, ("L", "R")) for i in range(8)}


# Same seven little-endian records as ev6_scan_v2.dbc. Byte 7 is not a sample.
OFFSETS = (3, 8, 12, 16, 20, 24, 28)


def scan_v2(data):
  return [struct.unpack_from("<HBB", data, offset) for offset in OFFSETS]


class RadarInterface:
  def __init__(self):
    self.rows = {}
    self.handoff = Handoff()
    self.last = None

  def update(self, event):
    if not event.valid:
      return None
    t = event.logMonoTime
    if self.last is not None and t < self.last:
      self.rows.clear()
      self.handoff = Handoff()
      self.last = None
    changed = False
    for frame in event.can:
      a = frame.address
      if a in (0x1ba, 0x1ea) or 0x180 <= a <= 0x184:
        self.handoff.observe(t, frame.src, a, frame.dat)
      if frame.src != 1 or a not in SIDES or len(frame.dat) != 32:
        continue
      scan = scan_v2(frame.dat)
      self.handoff.record_scan(t, SIDES[a], a - (BASES[0] if SIDES[a] == "L" else BASES[1]), scan)
      if a in NEAR:
        self.handoff.sector(t, NEAR[a], scan)
      # Legacy XY overlaps the second V2 record. Do not treat these as independent detections.
      raw, code, _ = scan[1]
      word = raw | (code << 16)
      x = (word & 2047) / 10
      y = (((word >> 11 & 4095) ^ 2048) - 2048) / 20
      shown = 0 < x <= 60 and abs(y) <= 25
      prev = self.rows.get(a)
      # A slot can switch objects. This is a range derivative only.
      rate = None
      if shown and prev and prev["shown"] and 20_000_000 <= t - prev["t"] <= 150_000_000:
        rate = round((x - prev["x"]) * 1e9 / (t - prev["t"]), 2)
      self.rows[a] = dict(id=a, side=SIDES[a], t=t, x=x, y=y, dxdt=rate, shown=shown, scan_v2=scan)
      changed = True
    if not changed or (self.last is not None and t - self.last < 40_000_000):
      return None
    self.last = t
    rows = [r for r in self.rows.values() if 0 <= t - r["t"] < TTL]
    tracks = {side: track.snapshot(t, self.handoff.bcw.get(side)) for side, track in self.handoff.tracks.items()}
    # raw is the C4 display median. Only the same-cycle sample shares the slot's geometry.
    for side, row in tracks.items():
      if row is not None:
        xy = project_sector(side, row["slot"], row["sample_raw"])
        if xy is not None:
          row.update(scan_x_est_m=round(xy[0], 3), scan_y_est_m=round(xy[1], 3))
        if side == "L":
          row["scan_zone"] = self.handoff.left_zone.snapshot(t, row)
    bcw_sides = {side: stamp is not None and 0 <= t - stamp < 150_000_000
                 for side, stamp in ((side, self.handoff.bcw.get(side)) for side in ("L", "R"))}
    return json.dumps(dict(schema=TAG, rows=rows, rear_tracks=tracks, bcw_sides=bcw_sides,
                           echo_1ea=self.handoff.echo_counts,
                           handoff_v2=self.handoff.recent(t)), separators=(",", ":")).encode()


def read_display(payload):
  points, minima = {}, {}
  try:
    doc = json.loads(payload)
    if doc["schema"] != TAG:
      return {}, {}, {}
    for row in doc["rows"]:
      a, t = row["id"], int(row["t"])
      if a not in SIDES:
        continue
      if row["shown"] and 0 < float(row["x"]) <= 60 and abs(float(row["y"])) <= 25:
        points[a] = t, (float(row["x"]), float(row["y"]))
      scan = row.get("scan_v2", [])
      if len(scan) == 7:
        values = [raw for raw, code, flag in scan if type(raw) is int and 0 < raw < 8000 and code != 13]
        if values:
          minima[a] = t, min(values) / 100
    tracks = doc.get("rear_tracks")
    return points, minima, tracks if isinstance(tracks, dict) or "rear_tracks" not in doc else {}
  except (TypeError, ValueError, KeyError, AttributeError, OverflowError, RecursionError):
    return {}, {}, {}


# Provisional cluster calibration: scan reflections sit ~0.5 m closer to ego
# than the corner-object centre the cluster icon is scaled for.
CLUSTER_CAL_M = 0.5
# BCW-only provisional position (scan origin frame, before calibration): the
# OEM blind-spot warning confirms a vehicle rear-side seconds before the
# scan tracker can seed (far flag=2 returns are intermittent bursts above
# the seed raw cap), so show it at a nominal adjacent-lane rear position
# until the scan track takes over.
BCW_NOMINAL_X_M = -4.0
BCW_NOMINAL_Y_M = 2.8


def _cluster_point(track_id, x, y):
  # Deadband around the origin: hold the rear slot until clearly side-front,
  # so the icon does not flicker LR<->LF as x crosses zero.
  if -0.2 <= x <= 0.2:
    x = -0.2
  x = max(-25.5, min(x + (CLUSTER_CAL_M if x > 0 else -CLUSTER_CAL_M), 15.0))
  y = math.copysign(min(abs(y) + CLUSTER_CAL_M, 6.3), y)
  return SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan", dRel=x, yRel=y)


def rear_cluster_points(tracks, bcw_sides=None):
  """BCW-confirmed rear-scan tracks as OEM cluster quadrant candidate points.

  State bcw/follow tracks pass front (x up to 15 m, for LF/RF handoff as the
  vehicle passes) and rear (x down to -25.5 m, LR/RR); lateral 1.4-9 m,
  clamped to the 6.3 m field limit so a second-lane track still moves the
  icon longitudinally instead of falling back to the nominal point.
  A side with fresh BCW but no usable track gets a nominal rear point so the
  cluster shows the vehicle for the whole BCW period, not only the last
  second before it reaches the side. Malformed input is skipped; this never
  raises on payload-shaped input.
  """
  if not isinstance(tracks, dict):
    tracks = {}
  if not isinstance(bcw_sides, dict):
    bcw_sides = {}
  points = []
  for side, track_id in (("L", 2000), ("R", 2001)):
    row = tracks.get(side)
    point = None
    if isinstance(row, dict) and row.get("state") in ("bcw", "follow"):
      x, y = row.get("scan_x_est_m"), row.get("scan_y_est_m")
      if type(x) in (int, float) and type(y) in (int, float):
        x, y = float(x), float(y)
        if (math.isfinite(x) and math.isfinite(y) and -25.5 <= x <= 15.0
            and 1.4 <= abs(y) <= 9.0 and (side == "L") == (y > 0)):
          point = _cluster_point(track_id, x, y)
    if point is None and bcw_sides.get(side) is True:
      point = _cluster_point(track_id, BCW_NOMINAL_X_M,
                             BCW_NOMINAL_Y_M if side == "L" else -BCW_NOMINAL_Y_M)
    if point is not None:
      points.append(point)
  return tuple(points)


class RearClusterSmoother:
  """Stateful smoothing for rearScan cluster points (calibrated dRel/yRel).

  The scan reflection point jitters around the rear/front quadrant boundary
  as a vehicle passes the ego car's side, which flickers the OEM cluster
  icon LR<->LF for a frame. Per side this holds the current quadrant until
  the point is clearly across the boundary (|dRel| >= 1.1 m, i.e. raw scan
  x beyond ~0.6 m) for 3 consecutive payload frames, low-passes x/y so the
  icon glides instead of jumping, and holds the last point through dropouts
  up to 0.3 s. Large jumps (>3 m, e.g. nominal point -> acquired track)
  snap immediately so real acquisition is not lagged.
  """

  SWITCH_M = 1.1        # calibrated |dRel| that counts as clearly across
  SWITCH_FRAMES = 3     # consecutive clear frames before quadrant switch
  ALPHA = 0.5           # low-pass weight per payload frame
  SNAP_M = 3.0          # jump distance that resets instead of smoothing
  HOLD_S = 0.3          # dropout hold window
  MIN_ABS_X = 0.7       # calibrated deadband edge; opendbc gate is |x| >= 0.3

  def __init__(self):
    self._state = {}  # trackId -> dict(sign, pending, x, y, t, out_x, out_y)

  def _reset(self, track_id, point, t):
    sign = 1 if point.dRel > 0 else -1
    state = dict(sign=sign, pending=0, x=float(point.dRel), y=float(point.yRel), t=t)
    self._state[track_id] = state
    return state

  def _output(self, track_id, state):
    x = state["x"]
    # Keep the icon in the held quadrant and outside the opendbc deadband.
    if state["sign"] > 0:
      x = max(x, self.MIN_ABS_X)
    else:
      x = min(x, -self.MIN_ABS_X)
    x = max(-25.5, min(x, 15.0))
    y = math.copysign(min(abs(state["y"]), 6.3), state["y"])
    state["out_x"], state["out_y"] = x, y
    return SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan", dRel=x, yRel=y)

  def update(self, points, t):
    """Smoothed points for one payload frame at monotonic time t (seconds)."""
    out = []
    seen = set()
    for point in points:
      track_id = point.trackId
      seen.add(track_id)
      state = self._state.get(track_id)
      if (state is None or t - state["t"] > self.HOLD_S
          or math.hypot(point.dRel - state["x"], point.yRel - state["y"]) > self.SNAP_M):
        state = self._reset(track_id, point, t)
      else:
        clear_opposite = (point.dRel > 0) != (state["sign"] > 0) and abs(point.dRel) >= self.SWITCH_M
        state["pending"] = state["pending"] + 1 if clear_opposite else 0
        if state["pending"] >= self.SWITCH_FRAMES:
          state["sign"] = -state["sign"]
          state["pending"] = 0
        state["x"] += self.ALPHA * (point.dRel - state["x"])
        state["y"] += self.ALPHA * (point.yRel - state["y"])
        state["t"] = t
      out.append(self._output(track_id, state))
    # Dropout hold: keep sending the last point briefly, then drop the side.
    for track_id in sorted(set(self._state) - seen):
      state = self._state[track_id]
      if t - state["t"] <= self.HOLD_S:
        out.append(SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan",
                                   dRel=state["out_x"], yRel=state["out_y"]))
      else:
        del self._state[track_id]
    out.sort(key=lambda p: p.trackId)
    return tuple(out)


def read_rear_cluster(payload, smoother=None, t=0.0):
  """Cluster points from one EV6_XY_V1 payload; () on any malformed input.

  With a RearClusterSmoother and monotonic time t, points are smoothed
  across payload frames (quadrant hysteresis, low-pass, dropout hold).
  """
  try:
    doc = json.loads(payload)
    if not isinstance(doc, dict) or doc.get("schema") != TAG:
      return ()
    points = rear_cluster_points(doc.get("rear_tracks"), doc.get("bcw_sides"))
  except (TypeError, ValueError, KeyError, AttributeError, OverflowError, RecursionError):
    return ()
  return smoother.update(points, t) if smoother is not None else points


def read_snapshot(payload):
  return read_display(payload)[:2]


def read_points(payload):
  return read_snapshot(payload)[0]


def main():
  from openpilot.cereal import messaging
  os.nice(10)
  can = messaging.sub_sock("can", timeout=500)
  pub = messaging.PubMaster([SERVICE])
  radar = RadarInterface()
  while True:
    event = messaging.recv_one(can)
    if event is not None:
      payload = radar.update(event)
      if payload:
        msg = messaging.new_message(None, valid=True, logMonoTime=event.logMonoTime)
        msg.customReservedRawData0 = payload
        pub.send(SERVICE, msg)


if __name__ == "__main__":
  main()
