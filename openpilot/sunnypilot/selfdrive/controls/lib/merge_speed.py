"""EV6: while we signal to join another lane, take our speed down a little where that helps to get in: behind a slower car there, or behind one that drives
right beside us. What the lane looks like comes from merge_gap.py.

It can only lower the acceleration, gently and to MOST at the hardest, never below 40 km/h. It never speeds up: how fast we join is the driver's choice, by
the set speed and the pedal. For a faster car from behind it does nothing, slower we would only be longer in its way. That it eases off does not mean that
the way is free, and it does not change lanes.
"""
import math

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import Around
from openpilot.sunnypilot.selfdrive.controls.lib.merge_gap import BESIDE, MIN_SPEED

PARAM = "Ev6MergeSpeed"
DT = 0.05
SLOWER = 0.5             # m/s that the one ahead there is slower, from there on it matters
GAP_TIME, GAP = 1.0, 4.0  # s and m behind him when we are down to his speed
WORTH = 0.15             # m/s^2, less is not worth it
MOST, FALL_BACK = 1.0, 0.5  # m/s^2, the second one to let go ahead who is beside us
JERK = 0.8               # m/s^3
LEVEL, LEVEL_FOR = 1.5, 1.5  # m/s that he is faster or slower, and s that he stays beside us
DOWN = 8 / 3.6           # m/s, the most that we get slower for him


class MergeSpeed:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6" and CP.openpilotLongitudinalControl
    self.params, self.on, self.read = Params(), False, -math.inf
    self.around, self.merge = Around(), None
    self.around.take = self.take
    self.reset()

  def take(self, data, t):
    Around.take(self.around, data, t)
    self.merge = data.merge

  def reset(self):
    self.accel = self.level = self.start = None

  def update(self, sm, a_prev, now) -> float | None:
    """20 times a second while openpilot has the speed. The most acceleration that is allowed, or None. An error here must never stop the planner"""
    if not self.supported:
      return None
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      CS = sm["carState"]
      if not self.on or CS.vEgo < MIN_SPEED or CS.gasPressed:
        self.around.forget()
        self.merge = None
        self.reset()
        return None
      self.around.receive()
      return self.decide(CS, a_prev, now)
    except Exception:
      cloudlog.exception("merge speed failed, off for this drive")
      self.supported = False
      return None

  def want(self, v_ego, now):
    merge = self.merge
    if merge.state == BESIDE and abs(merge.besideFaster) < LEVEL:
      self.level = now if self.level is None else self.level
    else:
      self.level = None
    if self.start is None:
      self.start = v_ego
    asked = []
    slower = -merge.aheadFaster
    if slower > SLOWER:
      room = merge.ahead - GAP_TIME * (v_ego - slower) - GAP
      need = slower ** 2 / (2 * max(room, 1.0))
      if need > WORTH:
        asked.append(-min(need, MOST))
    if self.level is not None and now - self.level >= LEVEL_FOR and v_ego > max(self.start - DOWN, MIN_SPEED + 0.5):
      asked.append(-FALL_BACK)
    return min(asked, default=None)

  def decide(self, CS, a_prev, now):
    if self.merge is None or not self.merge.on or not self.around.alive(now):
      self.reset()
      return None
    want = self.want(CS.vEgo, now)
    if want is None:
      self.accel = None
      return None
    if self.accel is None:
      cloudlog.info(f"merge speed: {want:.1f} m/s^2")
      self.accel = min(a_prev, 0.3)
    self.accel = max(want, self.accel - JERK * DT) if want < self.accel else min(want, self.accel + JERK * DT)
    return self.accel
