"""EV6: tells the driver when the car ahead is slow and the left lane looks free. It only shows and sounds: no blinker, no steering, nothing slower.

The corner radars see a moving car behind us from about 100 m on. That was measured in town (2026-12-27). How early they find one that comes 30 to
50 km/h faster on a highway is what these drives have to show, so every hint is in the log (longitudinalPlanSP.events, overtakeLeft).

What it cannot know: a solid line, a car that no radar reports, a motorcycle between the lanes, a lane that ends. The driver looks himself.
"""
import math

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.moving import ground_speed, turn_rate

PARAM = "Ev6OvertakeHint"
MIN_SPEED = 70 * CV.KPH_TO_MS
SLOWER, SLOWER_BY = 0.10, 10 * CV.KPH_TO_MS  # the car ahead, below the set speed: this share and at least this much
FOLLOWING = 4.0          # s, further ahead it does not hold us up yet
SLOW_FOR, FREE_FOR = 5.0, 1.5  # s
REST = 30.0              # s between two hints
STRAIGHT = 1 / 500       # 1/m, in a sharper bend the lanes behind us are somewhere else
# A car behind in the left lane may be there when it is no faster than we are, or takes long enough to reach us. Only not right at our bumper:
BEHIND = 1.0             # s of our own speed between the two cars
REACHES = 10.0           # s in which no car from behind may reach us
CLEAR_AHEAD = 2.5        # s, a car there that is no faster than the one ahead of us
LANE = 1.6, 5.4          # m to the left
WIDER = 0.02             # m per m of distance behind us, on both sides
CARS = 8.9               # m that a point behind us (the rear bumper, from our front bumper) is nearer than it says: both cars' lengths
STANDING = 5.0           # m/s over ground, slower things are the roadside
RADAR_AGE, SEEN_AGE = 0.3, 10.0  # s. The corner radars always report something, the guard rail at least
LINE, WIDTH = (0.4, 0.5), (2.6, 4.5)  # probability of the far and the near line of the left lane, and its width in m
CORNER_FIRST_ID = 2100   # opendbc rear_scan.SURROUND_FIRST_ID: the object lists of the corner radars


def left_lane(model) -> bool:
  """Is there a lane to our left"""
  if len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or model.laneLineProbs[0] < LINE[0] or model.laneLineProbs[1] < LINE[1]:
    return False
  far, near = model.laneLines[0].y, model.laneLines[1].y
  if not len(far) or not len(near) or not WIDTH[0] < near[0] - far[0] < WIDTH[1]:
    return False
  edge = model.roadEdges[0].y if len(model.roadEdges) == 2 and model.roadEdgeStds[0] < 0.5 else ()
  return not len(edge) or edge[0] < near[0] - WIDTH[0]


def left_free(points, v_ego, lead_speed, steering_deg) -> bool:
  """points: radarTracks.displayPoints"""
  turn = turn_rate(v_ego, steering_deg)
  bend = turn / max(v_ego, 1.0)
  for p in points:
    if not (p.measured and math.isfinite(p.dRel) and math.isfinite(p.yRel) and math.isfinite(p.vRel)):
      continue
    side, room = p.yRel - bend * p.dRel ** 2 / 2, WIDER * max(-p.dRel, 0.0)
    if not LANE[0] - room < side < LANE[1] + room or (p.dRel < 0.0 and side < 0.8):
      continue
    speed = ground_speed(p.vRel, p.yRel, v_ego, turn)
    if speed < STANDING:
      continue
    if p.dRel >= 0.0:
      if p.dRel < 10.0 or (p.dRel < CLEAR_AHEAD * v_ego and speed < lead_speed + 2.0):
        return False
    elif -p.dRel - CARS < max(BEHIND * v_ego, REACHES * p.vRel):
      return False
  return True


class OvertakeHint:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.on, self.read = Params(), False, -math.inf
    self.sock, self.points, self.points_t, self.corner_t = None, (), -math.inf, -math.inf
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
        self.sock = None
        self.reset()
    except Exception:
      cloudlog.exception("overtake hint failed, off for this drive")
      self.supported = False

  def receive(self):
    if self.sock is None:
      self.sock = messaging.sub_sock("radarTracks", conflate=True)
    msg = messaging.recv_one_or_none(self.sock)
    if msg is not None:
      self.take(msg.radarTracks, msg.logMonoTime * 1e-9)

  def take(self, radar, t):
    errors = radar.errors
    if errors.canError or errors.radarFault:
      self.points_t = -math.inf
      return
    self.points, self.points_t = radar.displayPoints, t
    if any(p.trackId >= CORNER_FIRST_ID and str(p.radarSource) == "corner430" for p in self.points):
      self.corner_t = t

  def wanted(self, sm, now) -> bool:
    CS, lead = sm["carState"], sm["radarState"].leadOne
    set_speed = CS.vCruise * CV.KPH_TO_MS if 0 < CS.vCruise < 255 else 0.0
    slow = (sm["carControl"].latActive and CS.vEgo > MIN_SPEED and not (CS.leftBlinker or CS.rightBlinker or CS.brakePressed) and
            lead.present and lead.dRel < FOLLOWING * CS.vEgo and lead.vLead <= set_speed * (1 - SLOWER) and lead.vLead <= set_speed - SLOWER_BY)
    if not slow:
      self.reset()
      return False
    self.slow = now if self.slow is None else self.slow
    radar = 0.0 <= now - self.points_t < RADAR_AGE and now - self.corner_t < SEEN_AGE
    free = (radar and not CS.leftBlindspot and abs(turn_rate(CS.vEgo, CS.steeringAngleDeg)) < STRAIGHT * CS.vEgo and left_lane(sm["modelV2"]) and
            left_free(self.points, CS.vEgo, lead.vLead, CS.steeringAngleDeg))
    self.free = None if not free else now if self.free is None else self.free
    if self.free is None or now - self.slow < SLOW_FOR or now - self.free < FREE_FOR or now - self.last < REST:
      return False
    self.last = now
    return True
