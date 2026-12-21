"""Isolated EV6 display experiment. No car interface or radarTracks publisher.

RearClusterFilter screens the optional cluster candidates consumed by card.py.
This module never sends CAN.
"""
import json
import math
import os
import struct
from types import SimpleNamespace
from openpilot.system.manager.ev6_research.handoff import Handoff, NEAR
from openpilot.system.manager.ev6_research.left_zone import ACQUIRE_NS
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
        # Only the left scan_zone is consumed by the existing C4 display.
        row["scan_zone" if side == "L" else "cluster_zone"] = self.handoff.zones[side].snapshot(t, row)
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


def _cluster_point(track_id, x, y):
  x = max(-25.5, min(x + (CLUSTER_CAL_M if x > 0 else -CLUSTER_CAL_M), 15.0))
  y = math.copysign(min(abs(y) + CLUSTER_CAL_M, 6.3), y)
  return SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan", dRel=x, yRel=y)


def _screen_track(row, side, track_id, now_ns, previous):
  """Only accept fresh positions from a confirmed run, never a BCW-only position."""
  if not isinstance(row, dict) or row.get("state") not in ("bcw", "follow"):
    return None
  zone = row.get("scan_zone" if side == "L" else "cluster_zone")
  t, start = row.get("t"), row.get("start")
  if (not isinstance(zone, dict) or zone.get("ready") is not True or type(t) is not int
      or type(start) is not int or start < 0 or t-start < ACQUIRE_NS or not 0 <= now_ns-t < TTL
      or zone.get("t") != t or zone.get("stable") not in ("front", "rear")):
    return None

  x, y = row.get("scan_x_est_m"), row.get("scan_y_est_m")
  if (type(x) not in (float, int) or type(y) not in (float, int) or not -25.5 <= x <= 15.0
      or not 1.4 <= abs(y) <= 9.0 or (side == "L") != (y > 0)):
    return None
  if previous is not None and (start < previous.run or t < previous.sample_ns):
    return None
  # During a transition never move the current observation to the other side
  # of zero. A previous observation may survive only to its own original TTL.
  stable = zone["stable"]
  if abs(x) <= 0.2 or (x > 0) != (stable == "front"):
    if (previous is not None and previous.run == start
        and now_ns-previous.sample_ns < TTL and (previous.dRel > 0) == (stable == "front")):
      return previous
    return None
  point = _cluster_point(track_id, x, y)
  point.sample_ns, point.run = t, start
  return point


class RearClusterFilter:
  """Filter only the optional EV6 overlay. Keep original measurement times across refreshes."""

  def __init__(self):
    self.candidates = {}
    self.selected = ()
    self.native = ()
    self.stamp = 0.0

  def clear(self):
    self.candidates.clear()
    self.selected = ()

  def observe(self, payload, now_ns):
    try:
      doc = json.loads(payload)
      tracks = doc.get("rear_tracks") if isinstance(doc, dict) and doc.get("schema") == TAG else None
      if not isinstance(tracks, dict):
        self.clear()
        return
      valid = {}
      for side, key in (("L", 2000), ("R", 2001)):
        point = _screen_track(tracks.get(side), side, key, now_ns, self.candidates.get(key))
        if point is not None:
          valid[key] = point
      self.candidates = valid
    except (TypeError, ValueError, KeyError, AttributeError, OverflowError, RecursionError):
      self.clear()

  def snapshot(self, radar, now_ns, monotonic_s):
    """Withdraw stale additions even if no new radar packet has arrived."""
    self.candidates = {k: p for k, p in self.candidates.items() if 0 <= now_ns-p.sample_ns < TTL}
    if radar is not None:
      self.stamp = monotonic_s
      if radar.errors.canError:
        self.native = ()
        self.clear()
      else:
        self.native = tuple(radar.points)
        self.selected = tuple(self.candidates.values())
    else:
      # No new native snapshot. Only withdrawals are allowed between packets.
      self.selected = tuple(p for p in self.selected if 0 <= now_ns-p.sample_ns < TTL
                            and p.trackId in self.candidates and self.candidates[p.trackId].run == p.run)
    return self.stamp, self.native + self.selected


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
