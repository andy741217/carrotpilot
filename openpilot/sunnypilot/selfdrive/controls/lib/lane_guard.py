"""EV6: our car drifts over a line, off the road, or against a vehicle beside us. It warns, and where openpilot steers it also moves us back a little.

The lines and the edges of the road come from the driving model, the vehicles beside us from allAround. What counts is not where we are but where we will be
in a moment: the heading of a line against ours tells it a second ahead to 0.1 m (four minutes of motorway, 2027-01-02).

The correction is a small lateral acceleration on top of what the model wants. It stays within our own lane, never goes where there is no room or where we
don't see the line, lets go as soon as the driver steers, signals or changes lanes, and ends by itself. controlsd.py limits it once more, and the limits
of openpilot and the panda come after that. Where openpilot does not steer, it only warns: nothing here may turn the wheel by itself.

What it cannot know: a line that the camera doesn't see, and who no radar reports. No warning does not mean that it is free.
"""
import math
from collections import deque

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.all_around import CORNER, SCOOTER, TRUCK
from openpilot.selfdrive.car.around import Around

PARAM = "Ev6LaneGuard"
OFF, WARN, STEER = 0, 1, 2
LEFT, RIGHT = 0, 1
SIGN = -1.0, 1.0            # the model has y to the right, and so has a curvature
EventName = custom.OnroadEventSP.EventName
DT = 0.05
MIN_SPEED = 40 / 3.6        # m/s
HALF = 0.945                # m, half of our width without the mirrors
CAMERA = 0.04               # m that the camera is off the middle, as in ldw.py
AHEAD = 8.0                 # m of a line that tell its heading
SEEN = 0.6                  # probability of a line
KNOWN, JUMP = 2.0, 0.15     # s that one still counts for a warning when it drops, as it does while we cross one, and m per step that it may move
EDGE_STD = 0.5              # m, the most that the edge of the road is uncertain
BEND = 1 / 150              # 1/m, in a tighter one the lines are cut on purpose
SIGNALLED = 4.0             # s after a turn signal or a lane change that nothing is said

SOON = 0.8                  # s ahead for a line
OVER = 0.05                 # m over the line by then
ON_LINE = 0.1               # m over the line already
DRIFT = 0.12                # m/s towards it, less is no drift
SOON_TAKEN, KEEP_TAKEN = 1.2, 0.1  # the same with somebody beside us there, or the edge of the road right behind the line
HOLD_LINE, HOLD_SIDE = 0.2, 0.35   # s that it lasts before we believe it
ENOUGH = 5.0                # s, then the driver knows, or the line is none

BESIDE = 1.0                # m ahead of our bumper or behind our rear that one still is beside us
OURS = 4.68                 # m, our length
WIDTHS = {TRUCK: 1.25, SCOOTER: 0.4}  # m, half of it. Any other: 0.95
SIDE_GAP, SIDE_SOON, SIDE_CLOSES = 0.3, 1.2, 0.25  # m between the two bodies, by then, and m/s at least that it closes
TAKEN = 1.8                 # m between the bodies: closer than that, the lane there is taken
NEAR_TRUCK = 1.0            # m: closer beside a large vehicle we move over a little
SMOOTH = 0.35               # of the way to a new report
TRUSTED = 6                 # of 10, how sure the corner radars are of it: echoes of walls never get there
TREND = 0.6                 # s over which the gap shrinks

ROOM = 0.15                 # m to the line that we go back to
OTHER = 0.4                 # m to the other line that have to stay
SOFT, FIRM = 0.3, 0.5       # m/s^2 for a large vehicle, and for a line or somebody who closes in
JERK_ON, JERK_OFF = 0.6, 1.0  # m/s^3
LATE = 0.3                  # s without the planner
LONGEST, REST = 5.0, 5.0    # s that it may last, and s of rest after that: then what we see may be wrong


class Side:
  """What is on one side. gap: m from our side to the line, drift: m/s towards it. nan: not seen"""
  __slots__ = ("gap", "drift", "edge", "body", "closes", "truck", "clear")

  def __init__(self):
    self.gap = self.drift = self.edge = self.body = self.closes = math.nan
    self.truck = False
    self.clear = False  # the line is seen right now

  @property
  def taken(self):
    return self.body < TAKEN or self.edge - self.gap < 0.4


def line(ys, xs, side, v_ego, curvature):
  """(m from our side, m/s towards it). The line bends as we do, that is no drift"""
  near, ahead = ys[0], float(np.interp(AHEAD, xs, ys))
  slope = (ahead - near) / AHEAD - curvature * AHEAD / 2
  return SIGN[side] * (near + CAMERA) - HALF, -SIGN[side] * slope * v_ego


class LaneGuard:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.mode, self.read = Params(), OFF, -math.inf
    self.around = Around()
    self.reset()

  def reset(self):
    self.sides = Side(), Side()
    self.bodies = {}
    self.lines = [(-math.inf, 0.0)] * 2  # when it was seen clearly, and where it was last
    self.since = {}
    self.warn = [None, None]   # None, "line", "side"
    self.accel = 0.0           # m/s^2 to the right that we add
    self.until = -math.inf     # nothing is said until then
    self.busy, self.rest = None, -math.inf

  def update(self, sm, events, now):
    """20 times a second. An error here must never stop the planner"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, mode = now, self.params.get(PARAM, return_default=True)
        self.mode = mode if mode in (WARN, STEER) else OFF
      if self.mode == OFF or sm["carState"].vEgo < MIN_SPEED - 1.0:
        if self.around.sock is not None:
          self.around.forget()
        self.reset()
        return
      self.around.receive()
      self.decide(sm["modelV2"], sm["carState"], sm["carControl"].latActive, sm["controlsState"].curvature, now)
      for side, names in enumerate(((EventName.laneGuardLeft, EventName.sideGuardLeft), (EventName.laneGuardRight, EventName.sideGuardRight))):
        if self.warn[side] is not None:
          events.add(names[self.warn[side] == "side"])
    except Exception:
      cloudlog.exception("lane guard failed, off for this drive")
      self.supported = False
      self.reset()

  def look(self, model, v_ego, curvature, now):
    self.sides = Side(), Side()
    for i, s in enumerate(self.sides):
      gap, drift = line(model.laneLines[1 + i].y, model.laneLines[1 + i].x, i, v_ego, curvature)
      s.clear = model.laneLineProbs[1 + i] > SEEN
      seen, last = self.lines[i]
      if s.clear:
        seen = now
      elif abs(gap - last) > JUMP:
        seen = -math.inf  # that is another line
      self.lines[i] = seen, gap
      if now - seen < KNOWN:
        s.gap, s.drift = gap, drift
      if model.roadEdgeStds[i] < EDGE_STD:
        s.edge, drift = line(model.roadEdges[i].y, model.roadEdges[i].x, i, v_ego, curvature)
        if math.isnan(s.gap):  # a road without lines
          s.gap, s.drift = s.edge, drift
    here = {}
    for k in self.around.vehicles if self.around.alive(now) else ():
      if not k.sure or k.trust < TRUSTED or not k.sources & CORNER or k.ahead < 2.0 or not -OURS - BESIDE - k.length / 2 < k.x < BESIDE + k.length / 2:
        continue
      i = LEFT if k.y > 0.0 else RIGHT
      gap = abs(k.y) - WIDTHS.get(k.kind, 0.95) - HALF
      old = self.bodies.get(k.number)
      if old is None or old[0] != i:
        old = i, gap, 0.0, deque(maxlen=round(TREND / DT) + 1)
      gap = old[1] + SMOOTH * (gap - old[1])
      speed = old[2] + SMOOTH * (SIGN[i] * k.left - old[2])
      way = old[3]
      way.append((now, gap))
      # the speed that the radar says wanders by 1 m/s, so the gap itself has to shrink too
      took = now - way[0][0]
      closes = min(speed, (way[0][1] - gap) / took) if took > TREND / 2 else 0.0
      here[k.number] = i, gap, speed, way
      if not gap > self.sides[i].body:
        self.sides[i].body, self.sides[i].closes, self.sides[i].truck = gap, closes, k.kind == TRUCK
    self.bodies = here

  def fill(self, out):
    left, right = self.sides
    out.on, out.accel = self.mode != OFF and self.supported, float(self.accel)
    out.gapLeft, out.gapRight, out.bodyLeft, out.bodyRight = (float(q) for q in (left.gap, right.gap, left.body, right.body))

  def lasts(self, what, holds, now, long):
    if not holds:
      self.since.pop(what, None)
      return False
    return now - self.since.setdefault(what, now) >= long - 1e-6

  def decide(self, model, CS, steers, curvature, now):
    if CS.leftBlinker or CS.rightBlinker or model.meta.laneChangeState != log.LaneChangeState.off:
      self.until = now + SIGNALLED
    self.look(model, CS.vEgo, curvature, now)
    quiet = now < self.until or CS.vEgo < MIN_SPEED or abs(curvature) > BEND
    push = 0.0
    self.warn = [None, None]
    for i, s in enumerate(self.sides):
      soon, keep = (SOON_TAKEN, KEEP_TAKEN) if s.taken else (SOON, -OVER)
      over = (s.drift > DRIFT and s.gap - s.drift * soon < keep) or (s.gap < -ON_LINE and s.drift > -DRIFT)  # or stays on it
      hits = s.closes > SIDE_CLOSES and s.body - s.closes * SIDE_SOON < SIDE_GAP
      over = self.lasts(("line", i), over and not quiet, now, HOLD_LINE)
      hits = self.lasts(("side", i), hits and not quiet, now, HOLD_SIDE)
      truck = self.lasts(("truck", i), s.truck and s.body < NEAR_TRUCK and not quiet, now, 1.0)
      if hits or (over and s.body < TAKEN):
        self.warn[i] = "side"
      elif over:
        self.warn[i] = "line"
      if self.warn[i] is not None and now - min(self.since.get((what, i), now) for what in ("line", "side")) > ENOUGH:
        self.warn[i] = None
      want = 0.0
      if hits:
        want = FIRM
      elif over and s.clear:
        want = min(max(0.8 * (max(ROOM, keep) - (s.gap - s.drift * soon)) + 0.2, 0.2), FIRM)
      elif truck:
        want = min(SOFT, 0.6 * (NEAR_TRUCK - s.body))
      if want and self.room(self.sides[1 - i]):
        push -= SIGN[i] * want
    may = self.mode == STEER and steers and not quiet and not CS.steeringPressed and not (self.warn[LEFT] and self.warn[RIGHT])
    self.move(push if may else 0.0, now)

  @staticmethod
  def room(other):
    """May we go a little to that side: there we have to see the line and room before it, and nobody close"""
    return other.clear and other.gap - max(other.drift, 0.0) > OTHER and not other.body < TAKEN * 0.6 and not other.edge < OTHER

  def move(self, push, now):
    if now < self.rest:
      push = 0.0
    if not push:
      self.busy = None
    elif self.busy is None:
      self.busy = now
    elif now - self.busy > LONGEST:
      push, self.busy, self.rest = 0.0, None, now + REST
    step = (JERK_ON if abs(push) > abs(self.accel) and push * self.accel >= 0.0 else JERK_OFF) * DT
    self.accel += min(max(push - self.accel, -step), step)


def correction(sm, CS) -> float:
  """For controlsd.py, 100 times a second, and the last limit: 1/m to the right that is added. 0 as soon as the driver does something, or when the
  planner is late"""
  accel = sm["longitudinalPlanSP"].laneGuard.accel
  late = (sm.frame - sm.recv_frame["longitudinalPlanSP"]) * DT_CTRL > LATE
  if not accel or late or not math.isfinite(accel) or CS.vEgo < MIN_SPEED - 1.0 or CS.steeringPressed or CS.leftBlinker or CS.rightBlinker:
    return 0.0
  return min(max(accel, -FIRM), FIRM) / CS.vEgo ** 2
