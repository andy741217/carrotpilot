"""EV6: overtakes by itself on a motorway. It signals left, waits, and moves over when the lane behind is still free. Off unless the driver
switched it on.

It begins where overtake_hint.py says that the left lane looks free. Then the lamp has to be seen for SIGNAL_TIME, and all that is asked for here has
to be true the whole time. Something in between, and it stops for REST. It never moves back to the right by itself.

Only on a road that the map calls a motorway: elsewhere the lane on the left may belong to the cars that come towards us, and nothing here could tell.

What it cannot know: a solid line, a lane that is closed or ends, a car or motorcycle that no radar reports. The corner radars saw cars up to 110 m
behind us on a motorway (2026-12-31), but none yet that came up fast. The driver looks himself, and stops it with the stalk, the brake or the wheel.
"""
import json
import math

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.overtake_hint import RADAR_AGE, SEEN_AGE, CORNER_FIRST_ID, left_free, left_lane
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import CORNER, too_close

PARAM = "Ev6AutoOvertake"
HINT = custom.OnroadEventSP.EventName.overtakeLeft
MIN_SPEED = 80 * CV.KPH_TO_MS
MOTORWAY, MOTORWAY_LIMIT = "高速公路", 90 * CV.KPH_TO_MS  # part of the name on the map. Ramps and expressways with traffic lights have others
SIGNAL_TIME = 4.0        # s that the lamp flashes before we move
LAMP_TIME = 2.5          # s until it has to be lit
START_TIME = 0.5         # s until the lane change has to begin
ABORT_TIME = 1.5         # s after its start in which a car from behind still stops it: after that we are between the lanes
UNSURE = 0.3             # s that the lines may be unclear
AWARE = 80               # %, some 2.5 s without a look at the road
REST = 30.0              # s after the end of one
MAP_AGE, STATE_AGE, LEAD_AGE = 3.0, 0.5, 0.3  # s


class AutoOvertake:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6" and CP.openpilotLongitudinalControl
    self.params, self.on, self.read = Params(), False, -math.inf
    self.socks = None
    self.rest = -math.inf
    self.reset()
    self.forget()

  def reset(self):
    self.signal = False  # to card: the lamp
    self.go = False      # to the desire helper: the lane change
    self.since = self.lit = self.started = self.unsure = None

  def forget(self):
    self.points, self.points_t, self.corner_t = (), -math.inf, -math.inf
    self.lead, self.lead_t = None, -math.inf
    self.motorway, self.map_t = False, -math.inf
    self.lamp, self.lamp_t = "", -math.inf
    self.hint = False

  def stop(self, why, now):
    cloudlog.warning(f"auto overtake: {why}")
    self.rest = now + REST
    self.reset()

  def update(self, sm, model, state, now):
    """20 times a second. model: modelV2. state: the lane change state of the desire helper. now: monotonic s. An error here must never stop the
    driving model"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      if self.on:
        self.receive()
        self.decide(sm, model, state, now)
      elif self.socks is not None:
        self.socks = None
        self.reset()
        self.forget()
    except Exception:
      cloudlog.exception("auto overtake failed, off for this drive")
      self.supported = False
      self.reset()

  def receive(self):
    if self.socks is None:
      self.socks = {s: messaging.sub_sock(s, conflate=s != "longitudinalPlanSP") for s in
                    ("longitudinalPlanSP", "radarTracks", "radarState", "liveMapDataSP", "customReservedRawData2")}
    self.hint = False
    for name, sock in self.socks.items():
      for msg in messaging.drain_sock(sock):
        self.take(name, getattr(msg, name), msg.logMonoTime * 1e-9)

  def take(self, name, data, t):
    if name == "longitudinalPlanSP":
      self.hint |= any(e.name == HINT for e in data.events)
    elif name == "radarTracks":
      if data.errors.canError or data.errors.radarFault:
        self.points_t = -math.inf
        return
      self.points, self.points_t = data.displayPoints, t
      if any(p.trackId >= CORNER_FIRST_ID and str(p.radarSource) == CORNER for p in self.points):
        self.corner_t = t
    elif name == "radarState":
      self.lead, self.lead_t = data.leadOne, t
    elif name == "liveMapDataSP":
      self.motorway, self.map_t = MOTORWAY in data.roadName and data.speedLimitValid and data.speedLimit > MOTORWAY_LIMIT - 0.5, t
    else:
      said = json.loads(bytes(data))
      self.lamp, self.lamp_t = said["on"] if said["by"] == "overtake" and said.get("lit") else "", t

  def driver_says_no(self, CS) -> str:
    # his own left signal is no no, but then it is his lane change
    if CS.leftBlinker or CS.rightBlinker:
      return "stalk"
    if CS.brakePressed:
      return "brake"
    return "wheel" if CS.steeringPressed and CS.steeringTorque < 0 else ""

  def behind(self, CS, now) -> str:
    """Why nobody may move over now"""
    if not 0.0 <= now - self.points_t < RADAR_AGE or now - self.corner_t > SEEN_AGE:
      return "no radar"
    return "car behind" if CS.leftBlindspot or too_close(self.points, CS.vEgo, CS.steeringAngleDeg)[0] else ""

  def obstacle(self, sm, now) -> str:
    CS, seen = sm["carState"], sm["driverMonitoringState"]
    if not sm["carControl"].latActive or not CS.canValid:
      return "not steering"
    if CS.vEgo < MIN_SPEED:
      return "too slow"
    if not self.motorway or now - self.map_t > MAP_AGE:
      return "no motorway"
    # a look into the mirror is what we want from him
    if (seen.alertLevel != log.DriverMonitoringState.AlertLevel.none or seen.activePolicy != log.DriverMonitoringState.MonitoringPolicy.vision or
        seen.visionPolicyState.awarenessPercent < AWARE):
      return "driver looks away"
    if self.lead is None or now - self.lead_t > LEAD_AGE or not self.lead.present:
      return "nobody ahead"
    return self.behind(CS, now) or ("" if left_free(self.points, CS.vEgo, self.lead.vLead, CS.steeringAngleDeg) else "left lane not free")

  def decide(self, sm, model, state, now):
    CS = sm["carState"]
    no = self.driver_says_no(CS)
    if self.since is None:
      if self.hint and now > self.rest and state == log.LaneChangeState.off and not no and left_lane(model):
        why = self.obstacle(sm, now)
        if why:
          cloudlog.warning(f"auto overtake: not begun, {why}")
        else:
          cloudlog.warning("auto overtake: signal")
          self.since, self.signal = now, True
      return

    if self.started is None:
      lamp = self.lamp == "left" and now - self.lamp_t < STATE_AGE
      why = no or self.obstacle(sm, now)
      self.unsure = None if left_lane(model) else now if self.unsure is None else self.unsure
      if not why and self.unsure is not None and now - self.unsure > UNSURE:
        why = "left lane not clear"
      if not why and self.lit is not None and not lamp:
        why = "lamp off"
      if not why and self.lit is None:
        self.lit = now if lamp else None
        why = "" if lamp or now - self.since < LAMP_TIME else "no lamp"
      if why:
        self.stop(why, now)
      elif self.lit is not None and now - self.lit >= SIGNAL_TIME and self.unsure is None:
        cloudlog.warning("auto overtake: moves over")
        self.started, self.go = now, True
      return

    moving = state == log.LaneChangeState.laneChangeStarting
    why = "wheel, brake or stalk" if no and now - self.started < ABORT_TIME else "stalk" if CS.rightBlinker else ""
    if not why and now - self.started < ABORT_TIME:
      why = self.behind(CS, now)
    if not why and not moving and now - self.started > START_TIME:
      why = "done"
    if why:
      self.stop(why, now)
