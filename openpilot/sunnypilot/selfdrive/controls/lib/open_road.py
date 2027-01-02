"""EV6, the first rule of the decision layer: on an open road the driving model likes 30 km/h where the driver has set 50. May we go a little faster?

It answers every time with the first reason against it, or with the speed that it would go. NOTHING CONTROLS THE CAR WITH IT: it is for
tools/ev6/open_road_report.py, which asks it over recorded drives. Every reason has to be gone for HOLD before it says yes, and any one takes the yes back at once.

What it cannot see itself: a traffic light, a junction, a crossing, people. The driving model sees some of it, so the rule is off as soon as that plans to
get slower. That is not enough: in the first four minutes in town (2027-01-02) all four places where it wanted to go faster were 2 to 5 s before a crossing. So it
says no as long as nobody tells it how far the next junction is (junction), which nothing does yet.
"""
import math

import numpy as np

MIN_SPEED, MAX_SPEED = 20 / 3.6, 50 / 3.6  # m/s, town
MORE = 10 / 3.6          # m/s on top of what the model went by itself, at the most
WORTH = 3 / 3.6          # m/s, less is not worth it
HOLD = 1.5               # s
KEEPS = 30.0             # s that we remember how fast the model went by itself: else every yes would begin higher up
GENTLE = 0.4             # m/s^2
SLOWS = 1.0              # m/s that the model may be slower at any time of the next PLAN s
PLAN = 8.0               # s
BRAKES = -0.25           # m/s^2 that the model asks for
BEND = 1 / 150           # 1/m over the next LOOK s
LOOK = 4.0               # s ahead at the speed that we would go
SIDE = 1.5               # m from our side to the edge of the road, on both sides
EDGE = 1.0               # m, the most that the edge may be uncertain: 0.8 in the middle in town
HALF = 0.945
LEAD, LEAD_TIME = 40.0, 4.0  # m and s
LEAD_PROB = 0.3
CROSSES = 1.5            # m/s to the side
JUNCTION = 80.0          # m to the next one, at least
BESIDE = -12.0, 4.0      # m ahead and to the side: who drives there may come over, above all a scooter that passes us


def half_width(model, i, x) -> float:
  """m from our middle to the edge of the road on that side (0 left), the narrowest up to x m ahead. nan: not seen well"""
  if model.roadEdgeStds[i] > EDGE:
    return math.nan
  xs, ys, path = np.array(model.roadEdges[i].x), np.array(model.roadEdges[i].y), np.interp(model.roadEdges[i].x, model.position.x, model.position.y)
  near = xs <= x
  return float(np.min((ys - path)[near] * (-1 if i == 0 else 1)))


def against(CS, model, lead, around, fast) -> str:
  """The first reason not to go faster, or nothing. fast: m/s that we would go"""
  v = CS.vEgo
  if not MIN_SPEED < v:
    return "too slow"
  if CS.leftBlinker or CS.rightBlinker or CS.brakePressed or CS.gasPressed:
    return "the driver"
  ts, plan = np.array(model.velocity.t), np.array(model.velocity.x)
  if model.action.shouldStop or model.action.desiredAcceleration < BRAKES or not len(plan) or float(np.min(plan[ts <= PLAN])) < v - SLOWS:
    return "the model slows"
  far = max(LOOK * fast, 30.0)
  x, y = np.array(model.position.x), np.array(model.position.y)
  turns = np.abs(np.interp(np.array([far / 2, far]), x, y)) * 2 / np.array([far / 2, far]) ** 2
  if x[-1] < far or float(turns.max()) > BEND or abs(CS.steeringAngleDeg) > 12:
    return "a bend"
  if (lead.present and lead.dRel < max(LEAD, LEAD_TIME * fast)) or any(q.prob > LEAD_PROB and q.x[0] < far + 10 for q in list(model.leadsV3)[:2]):
    return "a car ahead"
  if around is None or not (around.front and around.corner):
    return "no radar"
  for k in around.vehicles:
    if not k.sure:
      continue
    if BESIDE[0] < k.x <= 3.0 and abs(k.y) < BESIDE[1] and k.ahead > 2.0:
      return "somebody beside us"
    if not 0.0 < k.x < max(LEAD, LEAD_TIME * fast):
      continue
    if abs(k.y) < 1.8:
      return "a car ahead"
    if abs(k.left) > CROSSES and k.y * k.left < 0.0 and abs(k.y) < 25.0:
      return "somebody crosses"
    if abs(k.y) < 3.6 and k.y * k.left < -0.4 * abs(k.y):
      return "somebody comes over"
  for i in (0, 1):
    wide = half_width(model, i, far)
    if math.isnan(wide):
      return "the edge is not seen"
    if wide - HALF < SIDE:
      return "too narrow"
  return ""


class OpenRoad:
  def __init__(self):
    self.clear, self.own = None, None    # since when nothing speaks against it, and how fast the model went by itself
    self.at = self.last = -math.inf      # the last yes, and when it was asked last. The same: it goes right now

  def decide(self, CS, model, lead, around, set_speed, now, junction=None):
    """(reason against it, or nothing. m/s that we would go, or None). junction: m to the next one. None: not known"""
    if self.own is None or now - self.at > KEEPS:
      self.own = CS.vEgo
    fast = min(set_speed, MAX_SPEED, self.own + MORE)
    why = against(CS, model, lead, around, fast)
    if not why and self.at != self.last and fast - CS.vEgo < WORTH:  # once it goes it stays, or 40 would count as the model's own speed after a while
      why = "fast enough"
    if not why and (junction is None or junction < JUNCTION):
      why = "junction not known" if junction is None else "a junction"
    if why:
      self.clear, self.last = None, now
      return why, None
    self.clear = now if self.clear is None else self.clear
    self.last = now
    if now - self.clear < HOLD:
      return "waits", None
    self.at = now
    return "", fast
