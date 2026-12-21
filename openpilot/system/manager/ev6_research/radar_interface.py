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


def _cluster_point(track_id, x, y, nominal=False):
  # Deadband around the origin: hold the rear slot until clearly side-front,
  # so the icon does not flicker LR<->LF as x crosses zero.
  if -0.2 <= x <= 0.2:
    x = -0.2
  x = max(-25.5, min(x + (CLUSTER_CAL_M if x > 0 else -CLUSTER_CAL_M), 15.0))
  y = math.copysign(min(abs(y) + CLUSTER_CAL_M, 6.3), y)
  return SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan", dRel=x, yRel=y,
                         nominal=nominal)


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
                             BCW_NOMINAL_Y_M if side == "L" else -BCW_NOMINAL_Y_M, nominal=True)
    if point is not None:
      points.append(point)
  return tuple(points)


class RearClusterSmoother:
  """Continuous-motion smoothing for rearScan cluster points (calibrated dRel/yRel).

  The OEM cluster icon should glide forward like the factory display, not
  pop in at a fixed rear position and jump. Per side this runs an
  alpha-beta filter: relative velocity vx is estimated from the scan
  track's x progression, the output position is extrapolated by vx*dt
  between payload frames (card calls output() every loop), and each new
  measurement corrects the prediction gently with a per-frame correction
  cap, so nominal -> track acquisition blends over ~0.5 s instead of
  snapping. The BCW nominal point drifts forward slowly until the track
  takes over. Quadrant hysteresis (clearly across |dRel| >= 1.1 m for 2
  consecutive payload frames, and the filtered position past the deadband)
  keeps the LR<->LF handoff from flickering; a velocity-driven crossing
  switches once clearly across. Dropouts hold the extrapolated point for
  0.3 s, or up to 1.0 s while a passing vehicle (vx > 0.5 m/s, predicted
  x within the front cap) bridges follow expiry to corner takeover.
  """

  SWITCH_M = 1.1          # calibrated |dRel| that counts as clearly across
  SWITCH_FRAMES = 2       # consecutive clear frames before quadrant switch
  K_POS = 0.45            # position correction weight per measurement
  K_VEL = 0.03            # velocity correction weight (beta / dt scaled)
  MAX_CORRECTION_M = 0.45  # per-frame correction cap: blend, never snap
  SNAP_M = 7.0            # genuinely new track jump that resets instead
  HOLD_S = 0.3            # dropout hold window
  FRONT_HOLD_S = 1.0      # extrapolated hold bridging to corner takeover
  MIN_ABS_X = 0.4         # just outside the opendbc |x| >= 0.3 gate
  VX_MIN, VX_MAX = -10.0, 15.0
  NOMINAL_DRIFT_MPS = 0.8  # nominal point forward drift before track acquires
  NOMINAL_CAP_X = -1.2     # nominal drift stops before the side position
  NOMINAL_FRONT_CAP_X = 1.5  # nominal mode never extrapolates far front

  def __init__(self):
    self._state = {}  # trackId -> dict(sign, pending, x, y, vx, nominal, t_meas, t_state)

  def clear(self):
    self._state.clear()

  def _reset(self, track_id, point, t):
    nominal = bool(getattr(point, "nominal", False))
    state = dict(sign=1 if point.dRel > 0 else -1, pending=0,
                 x=float(point.dRel), y=float(point.yRel),
                 vx=self.NOMINAL_DRIFT_MPS if nominal else 0.0,
                 nominal=nominal,
                 nominal_cap=self.NOMINAL_CAP_X if nominal else self.NOMINAL_FRONT_CAP_X,
                 nominal_since=t if nominal else None,
                 t_meas=t, t_state=t)
    self._state[track_id] = state
    return state

  def _predict_x(self, state, t):
    dt = max(0.0, t - state["t_state"])
    if state["nominal"]:
      cap = state["nominal_cap"]
      if state["x"] < cap:
        rate = self.NOMINAL_DRIFT_MPS if cap == self.NOMINAL_CAP_X else min(state["vx"], self.NOMINAL_DRIFT_MPS)
        return min(state["x"] + rate * dt, cap)
      return state["x"]
    # Slight velocity decay while extrapolating without measurements.
    tau = 2.0
    return state["x"] + state["vx"] * tau * (1.0 - math.exp(-dt / tau)) if dt > 0 else state["x"]

  def _advance(self, state, t):
    state["x"] = self._predict_x(state, t)
    state["t_state"] = t

  def _hold_limit(self, state, t):
    if (not state["nominal"] and state["vx"] > 0.5
        and -3.0 < self._predict_x(state, t) <= 15.0):
      return self.FRONT_HOLD_S
    return self.HOLD_S

  def _measure(self, state, point, t):
    dt = t - state["t_state"]
    self._advance(state, t)
    state["y"] += 0.5 * (point.yRel - state["y"])
    state["t_meas"] = t
    if getattr(point, "nominal", False):
      if not state["nominal"]:
        if state["x"] > 3.0:
          # Tracked vehicle already well front and gone; BCW now refers to
          # a vehicle behind again. Restart from the nominal point.
          self._reset(point.trackId, point, t)
          return
        # Track lost but BCW still on: keep the current position and let
        # velocity decay toward the nominal drift instead of snapping back.
        state["nominal"] = True
        state["nominal_cap"] = self.NOMINAL_FRONT_CAP_X
        state["nominal_since"] = t
        state["vx"] = max(self.NOMINAL_DRIFT_MPS, state["vx"] * 0.7)
      elif (state["nominal_cap"] == self.NOMINAL_FRONT_CAP_X
            and state["x"] > self.NOMINAL_FRONT_CAP_X
            and t - state["nominal_since"] > 1.5):
        # Front position held on BCW alone too long: it is a different
        # vehicle behind now, restart from the nominal point.
        self._reset(point.trackId, point, t)
      return
    was_nominal = state["nominal"]
    state["nominal"] = False
    innovation = point.dRel - state["x"]
    correction = max(-self.MAX_CORRECTION_M,
                     min(self.K_POS * innovation, self.MAX_CORRECTION_M))
    state["x"] += correction
    if dt > 0.01:
      dvx = self.K_VEL / max(dt, 0.04) * innovation
      state["vx"] = max(self.VX_MIN, min(state["vx"] + max(-0.35, min(dvx, 0.35)), self.VX_MAX))
    if was_nominal and state["vx"] < self.NOMINAL_DRIFT_MPS:
      state["vx"] = self.NOMINAL_DRIFT_MPS
    # Quadrant hysteresis on measurements: clearly across for 3 frames and
    # the filtered position across zero before the slot switches.
    clear_opposite = (point.dRel > 0) != (state["sign"] > 0) and abs(point.dRel) >= self.SWITCH_M
    state["pending"] = state["pending"] + 1 if clear_opposite else 0
    if (state["pending"] >= self.SWITCH_FRAMES and (state["x"] > 0) != (state["sign"] > 0)
        and abs(state["x"]) >= self.MIN_ABS_X):
      state["sign"] = -state["sign"]
      state["pending"] = 0

  def update(self, points, t):
    """Feed one payload frame of measurements at monotonic time t (seconds)."""
    for point in points:
      state = self._state.get(point.trackId)
      expired = state is not None and t - state["t_meas"] > self._hold_limit(state, t)
      jump = (state is not None and not expired
              and abs(point.dRel - self._predict_x(state, t)) > self.SNAP_M
              and not getattr(point, "nominal", False) and not state["nominal"])
      if state is None or expired or jump:
        self._reset(point.trackId, point, t)
      else:
        self._measure(state, point, t)
    return self.output(t)

  def output(self, t):
    """Extrapolated points at time t; call every card loop for continuity."""
    out = []
    for track_id in sorted(self._state):
      state = self._state[track_id]
      if t - state["t_meas"] > self._hold_limit(state, t):
        continue
      x = self._predict_x(state, t)
      # Velocity-driven crossing is monotonic: switch just past the
      # deadband so the icon does not jump from the rear clamp to a far
      # front position when the slot finally switches.
      if state["sign"] < 0 and x >= 0.5 and state["vx"] > 0:
        state["sign"], state["pending"] = 1, 0
      elif state["sign"] > 0 and x <= -0.5 and state["vx"] < 0:
        state["sign"], state["pending"] = -1, 0
      x = max(x, self.MIN_ABS_X) if state["sign"] > 0 else min(x, -self.MIN_ABS_X)
      x = max(-25.5, min(x, 15.0))
      y = math.copysign(min(abs(state["y"]), 6.3), state["y"])
      out.append(SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan",
                                 dRel=x, yRel=y, nominal=state["nominal"]))
    # Drop expired sides so a returning point starts fresh.
    for track_id in [tid for tid, s in self._state.items()
                     if t - s["t_meas"] > self._hold_limit(s, t)]:
      del self._state[track_id]
    return tuple(out)


def read_rear_cluster(payload, smoother=None, t=0.0):
  """Cluster points from one EV6_XY_V1 payload; () on any malformed input.

  With a RearClusterSmoother and monotonic time t, points get continuous-
  motion smoothing across payload frames (velocity extrapolation, nominal
  drift, blend, quadrant hysteresis, dropout hold). Malformed payloads
  clear the smoother so no stale icon is extrapolated.
  """
  try:
    doc = json.loads(payload)
    if not isinstance(doc, dict) or doc.get("schema") != TAG:
      raise ValueError("bad payload")
    points = rear_cluster_points(doc.get("rear_tracks"), doc.get("bcw_sides"))
  except (TypeError, ValueError, KeyError, AttributeError, OverflowError, RecursionError):
    if smoother is not None:
      smoother.clear()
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
