"""EV6: tells the driver when the car ahead is slow and the left lane looks free. It only shows and sounds: no blinker, no steering, nothing slower.

The corner radars see a moving car behind us from about 100 m on. That was measured in town (2026-12-27). How early they find one that comes 30 to
50 km/h faster on a highway is what these drives have to show, so every hint is in the log (longitudinalPlanSP.events, overtakeLeft).

What it cannot know: a solid line, a car that no radar reports, a motorcycle between the lanes, a lane that ends. The driver looks himself.
"""
import math

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import turn_rate
from openpilot.sunnypilot.selfdrive.controls.lib.lane_gap import LaneGap

PARAM = "Ev6OvertakeHint"
MIN_SPEED = 70 * CV.KPH_TO_MS
SLOWER, SLOWER_BY = 0.10, 10 * CV.KPH_TO_MS  # the car ahead, below the set speed: this share and at least this much
FOLLOWING = 4.0          # s, further ahead it does not hold us up yet
SLOW_FOR, FREE_FOR = 5.0, 1.5  # s
REST = 30.0              # s between two hints
STRAIGHT = 1 / 500       # 1/m, in a sharper bend the lanes behind us are somewhere else
LINE, WIDTH = (0.4, 0.5), (2.6, 4.5)  # probability of the far and the near line of the left lane, and its width in m


def left_lane(model) -> bool:
  """Is there a lane to our left"""
  if len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or model.laneLineProbs[0] < LINE[0] or model.laneLineProbs[1] < LINE[1]:
    return False
  far, near = model.laneLines[0].y, model.laneLines[1].y
  if not len(far) or not len(near) or not WIDTH[0] < near[0] - far[0] < WIDTH[1]:
    return False
  edge = model.roadEdges[0].y if len(model.roadEdges) == 2 and model.roadEdgeStds[0] < 0.5 else ()
  return not len(edge) or edge[0] < near[0] - WIDTH[0]


class OvertakeHint:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.on, self.read = Params(), False, -math.inf
    self.around, self.gap = Around(), LaneGap()
    self.reset()
    self.last = -math.inf

  def reset(self):
    self.slow = self.free = None  # since when

  def update(self, sm, events, now):
    """20 times a second. now: monotonic s. An error here must never stop the planner"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      if self.on:
        self.receive()
        if self.wanted(sm, now):
          events.add(custom.OnroadEventSP.EventName.overtakeLeft)
      else:
        self.around.forget()
        self.reset()
    except Exception:
      cloudlog.exception("overtake hint failed, off for this drive")
      self.supported = False

  def receive(self):
    self.around.receive()

  def wanted(self, sm, now) -> bool:
    CS, lead = sm["carState"], sm["radarState"].leadOne
    set_speed = CS.vCruise * CV.KPH_TO_MS if 0 < CS.vCruise < 255 else 0.0
    slow = (sm["carControl"].latActive and CS.vEgo > MIN_SPEED and not (CS.leftBlinker or CS.rightBlinker or CS.brakePressed) and
            lead.present and lead.dRel < FOLLOWING * CS.vEgo and lead.vLead <= set_speed * (1 - SLOWER) and lead.vLead <= set_speed - SLOWER_BY)
    if not slow:
      self.reset()
      return False
    self.slow = now if self.slow is None else self.slow
    self.gap.update(self.around.vehicles, CS.vEgo, CS.steeringAngleDeg, 0.0, self.around.t)
    free = (self.around.alive(now) and not CS.leftBlindspot and
            abs(turn_rate(CS.vEgo, CS.steeringAngleDeg)) < STRAIGHT * CS.vEgo and left_lane(sm["modelV2"]) and
            not self.gap.problem(CS.vEgo, lead.vLead, True, now))
    self.free = None if not free else now if self.free is None else self.free
    if self.free is None or now - self.slow < SLOW_FOR or now - self.free < FREE_FOR or now - self.last < REST:
      return False
    self.last = now
    return True
