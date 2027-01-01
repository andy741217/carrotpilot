"""EV6: ease off early when a slower car from the next lane moves over in front of us.

When it counts as a cut-in is decided as in ajouatom/openpilot (selfdrive/controls/lib/cutin_helpers.py, commit 111510c, MIT license) at its middle
sensitivity: where the target will be between our lane lines in 1.5 s, how fast it comes closer to them, in the lane and in the radar's own numbers,
and that for some cycles in a row. The constants and the functions marked with * are from there.

What is done about it is our own. On top of his conditions the speed counts: only a car that is slower than we are matters, one that pulls away does
not. And it is no lead: it can only lower the acceleration, gently and to MOST at the hardest. As soon as the car is in our lane, openpilot follows it
as always, with all the braking that takes.

Who sees it: the front radar, with the car's camera where the radar has lost it (radar_merge.py), and right beside our front, where neither looks, the
corner radars.
"""
import math
from collections import deque

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.radar_merge import RadarMerge, measured

PARAM = "Ev6CutIn"
DT = 0.05
RADAR_TO_CAMERA = 1.52
SOURCES = ("frontRadar", "corner180")
CORNER, CORNER_FIRST_ID = "corner430", 2100  # the object lists of the corner radars, in displayPoints
CORNER_X = 10.0                   # m that they are followed ahead of us
SAME = 3.0, 1.3, 2.5              # m, m, m/s between them and the front radar for one car
RADAR_AGE = 0.3                   # s

# * his values at the sensitivity 50
HORIZON = 1.5                     # s
CONFIRM = 3                       # cycles, 0.15 s
MIN_AGE = 5                       # cycles, 0.25 s
MIN_X, MAX_X = 1.0, 50.0          # m, 50 is his limit for the front radar
MIN_SIDE = 1.5                    # m from the middle of our lane
FUTURE_IN_LANE, GAIN = 0.15, 0.12
CENTERING = 0.18                  # m
INWARD = 0.50                     # m/s
PROGRESS = 0.04                   # m
RADAR_INWARD, RADAR_MARGIN = 0.05, 0.35  # m/s
MIN_SPEED_OTHER = 4.0             # m/s
JUMP = (3.0, 0.60, 7.0)           # m, m, m/s from one cycle to the next: another target
WINDOW = 6                        # cycles, 0.25 s
LONG = 16, 10                     # cycles for the side speed of what only the corner radars see, and the least

# our own
STICKY = 12                       # cycles that a cut-in goes on after the last sign of it
MIN_SPEED = 30 / 3.6              # m/s
LINES = 0.5                       # probability of both lines of our lane
WIDTH = 2.6, 4.5                  # m
SLOWER = 0.3                      # m/s slower than we are, from there on it matters
GAP_TIME, GAP = 0.8, 3.0          # s and m that are left behind it when we are down to its speed
MOST = 1.2                        # m/s^2
JERK = 1.5                        # m/s^3


class Track:
  def __init__(self):
    self.history, self.age, self.count, self.start, self.last = deque(maxlen=WINDOW), 0, 0, 0.0, None
    self.sides = deque(maxlen=LONG[0])

  def sideways(self):
    n = len(self.sides)
    return float(np.polyfit(np.arange(n) * DT, self.sides, 1)[0]) if n >= LONG[1] else 0.0

  def motion(self, d, y, v, center):
    """* update_lane_relative_motion: how fast it comes closer to the middle of our lane, m/s, and its place now. center: m to the left, by distance"""
    if self.last is not None and any(abs(a - b) > limit for a, b, limit in zip((d, y, v), self.last, JUMP, strict=True)):
      self.history.clear()
      self.sides.clear()
      self.age = self.count = 0
    self.last = (d, y, v)
    self.sides.append(y)
    self.age += 1
    path = y - center(d)
    self.history.append((d, y, path))
    if len(self.history) < WINDOW:
      return 0.0, path
    index = np.arange(WINDOW) - (WINDOW - 1) / 2
    scale = DT * float((index ** 2).sum())
    side = math.copysign(1.0, path)
    # with the lane as it looks now, and as it looked each time: a lane that moves is no car that moves
    now = float((index * np.array([sy - center(sd) for sd, sy, _ in self.history])).sum()) / scale
    then = float((index * np.array([sp for _, _, sp in self.history])).sum()) / scale
    return min(max(0.0, -side * now), max(0.0, -side * then)), path


def in_lane(path, half) -> float:
  return max(0.0, 1.0 - abs(path) / half)


def enters(track, d, y, v_rel, vy, v_ego, inward, path, center, half) -> bool:
  """* cutin_entry_rejection_reason and combine_cutin_future_projection, without the fast lane and the two corner radars' own cases"""
  if track.age < MIN_AGE or not MIN_X < d < MAX_X or v_ego + v_rel < MIN_SPEED_OTHER or abs(path) < MIN_SIDE:
    return False
  side = math.copysign(1.0, path)
  radar_inward = -side * vy
  if inward < INWARD or radar_inward < RADAR_INWARD or inward > radar_inward + RADAR_MARGIN:
    return False
  future = y + vy * HORIZON - center(max(d + v_rel * HORIZON, 0.0))
  if side * future < 0.0:  # through our lane and out again counts as in it
    future = 0.0
  moved = side * max(abs(path) - inward * HORIZON, 0.0)
  future = min(future, moved, key=abs)
  return (in_lane(future, half) >= FUTURE_IN_LANE and in_lane(future, half) - in_lane(path, half) >= GAIN and
          abs(path) - abs(future) >= CENTERING)


def ease(d, v_rel, v_ego) -> float | None:
  """m/s^2 for a car d m ahead that moves over. None when its speed does not call for anything"""
  slower = -v_rel
  if slower < SLOWER:
    return None
  room = d - GAP_TIME * (v_ego + v_rel) - GAP
  return -min(slower ** 2 / (2 * max(room, 1.0)), MOST)


class CutIn:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6" and CP.openpilotLongitudinalControl
    self.params, self.on, self.read, self.sock = Params(), False, -math.inf, None
    self.points, self.beside, self.points_t = (), (), -math.inf
    self.merge = RadarMerge()
    self.reset()

  def reset(self):
    self.tracks, self.accel, self.who = {}, None, None

  def update(self, sm, a_prev, now) -> float | None:
    """20 times a second. The most acceleration that is allowed, or None. now: monotonic s. An error here must never stop the planner"""
    if not self.supported:
      return None
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      if not self.on:
        self.sock = None
        self.reset()
        return None
      self.receive()
      return self.decide(sm, a_prev, now)
    except Exception:
      cloudlog.exception("cut-in failed, off for this drive")
      self.supported = False
      return None

  def receive(self):
    if self.sock is None:
      self.sock = messaging.sub_sock("radarTracks", conflate=True)
    msg = messaging.recv_one_or_none(self.sock)
    if msg is not None:
      errors = msg.radarTracks.errors
      if not (errors.canError or errors.radarFault):
        self.points, self.beside, self.points_t = msg.radarTracks.points, msg.radarTracks.displayPoints, msg.logMonoTime * 1e-9

  def seen(self):
    """[(number, m ahead, m to the left, m/s faster, m/s to the left or None)], every vehicle once"""
    vy = {p.trackId: p.yvRel if math.isfinite(p.yvRel) else 0.0 for p in self.points if p.measured}
    found = [(number, *p, vy.get(number)) for number, p in self.merge.update([q for q in measured([p for p in self.points if p.measured]) if q[1] in SOURCES], self.points_t).items()]
    return found + [(p.trackId, p.dRel, p.yRel, p.vRel, None) for p in self.beside
                    if p.measured and p.trackId >= CORNER_FIRST_ID and str(p.radarSource) == CORNER and 0.0 < p.dRel < CORNER_X and
                    math.isfinite(p.yRel) and math.isfinite(p.vRel) and
                    not any(abs(p.dRel - f[1]) < SAME[0] and abs(p.yRel - f[2]) < SAME[1] and abs(p.vRel - f[3]) < SAME[2] for f in found)]

  def decide(self, sm, a_prev, now):
    CS, model, lead = sm["carState"], sm["modelV2"], sm["radarState"].leadOne
    v_ego = CS.vEgo
    lines = model.laneLines
    ready = (0.0 <= now - self.points_t < RADAR_AGE and v_ego > MIN_SPEED and not (CS.leftBlinker or CS.rightBlinker) and len(lines) == 4 and
             len(model.laneLineProbs) == 4 and min(model.laneLineProbs[1], model.laneLineProbs[2]) > LINES and len(lines[1].y) > 1)
    if ready:
      xs, left, right = np.array(lines[1].x) - RADAR_TO_CAMERA, np.array(lines[1].y), np.array(lines[2].y)
      half = float(right[0] - left[0]) / 2
      ready = WIDTH[0] < 2 * half < WIDTH[1]
    if not ready:
      self.reset()
      return None
    middle = -(left + right) / 2  # the model counts to the right, the radar to the left

    def center(d):
      return float(np.interp(d, xs, middle))

    want, who, seen = None, None, set()
    for number, d, y, v_rel, vy in self.seen():
      if not 0.0 < d < MAX_X + 10.0 or abs(y) > 7.0:
        continue
      seen.add(number)
      track = self.tracks.setdefault(number, Track())
      inward, path = track.motion(d, y, v_rel, center)
      if vy is None:  # the corner radars' place to the side wanders, so as it moved over a longer time
        vy = track.sideways()
      first = not lead.present or d < lead.dRel
      if first and enters(track, d, y, v_rel, vy, v_ego, inward, path, center, half):
        # * update_cutin_confirmation
        if track.count <= 0:
          track.start = abs(path)
        if track.count >= CONFIRM:
          track.count = STICKY
        elif track.count + 1 >= CONFIRM and track.start - abs(path) >= PROGRESS + max(0.0, d - 25.0) * 0.005:
          track.count = STICKY
        else:
          track.count = min(track.count + 1, CONFIRM - 1)
      else:
        track.count = max(track.count - 1, 0) if first and track.count >= CONFIRM and abs(path) < 2 * half else 0
      if track.count >= CONFIRM:
        a = ease(d, v_rel, v_ego)
        if a is not None and (want is None or a < want):
          want, who = a, (d, y, v_rel)
    self.tracks = {number: track for number, track in self.tracks.items() if number in seen}

    if want is None:
      if self.accel is not None:
        cloudlog.info("cut-in: over")
      self.accel = self.who = None
      return None
    if self.accel is None:
      cloudlog.info(f"cut-in: {who[0]:.0f} m ahead, {who[1]:.1f} m left, {who[2] * 3.6:.0f} km/h, {want:.1f} m/s^2")
      self.accel = min(a_prev, 0.3)
    self.accel = max(want, self.accel - JERK * DT) if want < self.accel else min(want, self.accel + JERK * DT)
    self.who = who
    return self.accel
