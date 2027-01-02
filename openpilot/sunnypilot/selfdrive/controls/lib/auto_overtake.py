"""EV6: overtakes by itself on a motorway. It signals left, waits, and moves over when the lane behind is still free. Off unless the driver
switched it on.

Look, signal, move, and look on until it is over:
- It begins where overtake_hint.py says that the left lane looks free and lane_gap.py finds room there, behind and ahead, for FREE_FOR without a break and
  from BEGIN_SPEED on. At 80 km/h it once would have lit the lamp and put it out 0.1 s later (replay of 2027-01-01).
- The lamp has to be seen for SIGNAL_TIME, and all that is asked for here has to be true the whole time. Something in between, and it stops for REST.
- The driving model steers. Until our left side is at the line, a car that comes stops it, and the model goes back to the middle of our lane.
- From the line on it goes on: turning back between two lanes is no better. It tells the driver instead (watch).
It never moves back to the right by itself: no drive has shown yet that the radars see a scooter or a car passing there.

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
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import turn_rate
from openpilot.sunnypilot.selfdrive.controls.lib.lane_gap import LaneGap
from openpilot.sunnypilot.selfdrive.controls.lib.overtake_hint import LINE, STRAIGHT, left_lane

PARAM = "Ev6AutoOvertake"
HINT = custom.OnroadEventSP.EventName.overtakeLeft
MIN_SPEED, BEGIN_SPEED = 80 * CV.KPH_TO_MS, 85 * CV.KPH_TO_MS  # to go on, and to begin
FREE_FOR, ASKED = 3.0, 6.0  # s that all has to be right before the lamp, and that the hint counts
MOTORWAY, MOTORWAY_LIMIT = "高速公路", 90 * CV.KPH_TO_MS  # part of the name on the map. Ramps and expressways with traffic lights have others
SIGNAL_TIME = 4.0        # s that the lamp flashes before we move
LAMP_TIME = 2.5          # s until it has to be lit
START_TIME = 0.5         # s until the lane change has to begin
ABORT_TIME = 1.5         # s after its start in which it can still be stopped while the line cannot be seen
AT_LINE = 1.1            # m from our middle to the line: our left side with the mirror is there
NEXT_LINE = 1.5          # m that the line jumps once the model counts the next one
BACK, MOVES = 0.1, 0.3   # m to the right and to the left that we can move between two pictures. More is the model that counts the lines anew
STUCK_TIME, STUCK = 4.0, 0.3  # s in which we have to come nearer to the line by this, m
TOLD = 2.0               # s that the driver is told that it stopped
UNSURE = 0.3             # s that the lines may be unclear
AWARE = 80               # %, some 2.5 s without a look at the road
REST = 30.0              # s after the end of one
MAP_AGE, STATE_AGE, LEAD_AGE = 3.0, 0.5, 0.3  # s


class AutoOvertake:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6" and CP.openpilotLongitudinalControl
    self.params, self.on, self.read = Params(), False, -math.inf
    self.socks = None
    self.rest = self.told = -math.inf
    self.reset()
    self.forget()

  def reset(self):
    self.signal = False  # to card: the lamp
    self.go = False      # to the desire helper: the lane change
    self.watch = False   # to the driver: something comes, and it is too late to stop
    self.since = self.lit = self.started = self.unsure = None
    self.line = self.line0 = None  # m from our middle to the line on the left: now, and when the lane change began
    self.line_t, self.passed = -math.inf, 0.0  # passed: m that the line has jumped
    self.free, self.asked = None, -math.inf  # since when all is right, and when the hint came
    self.before, self.way = None, 0.0  # the line in the last picture, however sure, and m to the left since the lane change began
    self.over = False    # our left side has been at the line

  def forget(self):
    self.around, self.points = Around(), ()
    self.lead, self.lead_t = None, -math.inf
    self.motorway, self.map_t = False, -math.inf
    self.lamp, self.lamp_t = "", -math.inf
    self.hint = False
    self.gap = LaneGap()

  def stop(self, why, now, by_driver=False):
    cloudlog.warning(f"auto overtake: {why}")
    self.rest = now + REST
    if why != "done" and not by_driver:
      self.told = now + TOLD
    self.reset()

  def stopped(self, now) -> bool:
    """The driver has to know that it does not change lanes after all"""
    return now < self.told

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
                    ("longitudinalPlanSP", "allAround", "radarTracks", "radarState", "liveMapDataSP", "customReservedRawData2")}
    self.hint = False
    for name, sock in self.socks.items():
      for msg in messaging.drain_sock(sock):
        self.take(name, getattr(msg, name), msg.logMonoTime * 1e-9)

  def take(self, name, data, t):
    if name == "longitudinalPlanSP":
      self.hint |= any(e.name == HINT for e in data.events)
    elif name == "allAround":
      self.around.take(data, t)
    elif name == "radarTracks":
      self.points = data.points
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

  def room(self, CS, now, begin) -> str:
    """Why nobody may move over now. begin: before the lane change"""
    if not self.around.alive(now):
      return "no radar"
    if CS.leftBlindspot:
      return "car beside"
    return self.gap.problem(CS.vEgo, self.lead.vLead if self.lead is not None else 0.0, begin, now)

  def follow_line(self, model, now):
    """Where we are between the lines, by the line on our left. While we cross it the model is not sure of any line for some 3 s, but it still says
    where they are: how far we have come is added up from picture to picture, or the rail beyond the left lane seems to stand in it (2027-01-01)"""
    now_at = -model.laneLines[1].y[0] if len(model.laneLines) == 4 and len(model.laneLines[1].y) else None
    if self.started is not None and now_at is not None and self.before is not None and -BACK < self.before - now_at < MOVES:
      self.way = max(self.way + self.before - now_at, 0.0)
    self.before = now_at
    seen = len(model.laneLines) == 4 and len(model.laneLineProbs) == 4 and model.laneLineProbs[1] >= LINE[1] and len(model.laneLines[1].y)
    if seen:
      line = -model.laneLines[1].y[0]
      if self.started is not None and self.line is not None and line > self.line + NEXT_LINE:
        self.passed += line - self.line
      self.line, self.line_t = line, now
    if self.started is not None and not self.over:
      if now - self.line_t < UNSURE:
        self.over = self.line < AT_LINE or self.passed > 0.0
      else:
        self.over = now - self.started >= ABORT_TIME

  def moved(self) -> float:
    """m to the left since the lane change began"""
    return self.way

  def road(self, model):
    """How the road runs ahead of us while we change lanes, when the steering wheel does not tell: (m ahead, m to the left) along the line"""
    if self.started is None or len(model.laneLines) != 4:
      return None
    line = model.laneLines[1]
    return [(x, line.y[0] - y) for x, y in zip(line.x, line.y, strict=True)] if len(line.y) > 1 else None

  def obstacle(self, sm, now, least=MIN_SPEED) -> str:
    CS, seen = sm["carState"], sm["driverMonitoringState"]
    if not sm["carControl"].latActive or not CS.canValid:
      return "not steering"
    if CS.vEgo < least:
      return "too slow"
    if not self.motorway or now - self.map_t > MAP_AGE:
      return "no motorway"
    # a look into the mirror is what we want from him
    if (seen.alertLevel != log.DriverMonitoringState.AlertLevel.none or seen.activePolicy != log.DriverMonitoringState.MonitoringPolicy.vision or
        seen.visionPolicyState.awarenessPercent < AWARE):
      return "driver looks away"
    if self.lead is None or now - self.lead_t > LEAD_AGE or not self.lead.present:
      return "nobody ahead"
    if abs(turn_rate(CS.vEgo, CS.steeringAngleDeg)) > STRAIGHT * CS.vEgo:
      return "bend"  # the lanes behind us are somewhere else
    return self.room(CS, now, True)

  def decide(self, sm, model, state, now):
    CS = sm["carState"]
    no = self.driver_says_no(CS)
    self.follow_line(model, now)
    self.gap.update(self.around.vehicles, CS.vEgo, CS.steeringAngleDeg, self.moved(), self.around.t, self.points, self.road(model))
    if self.since is None:
      busy = "rest" if now <= self.rest or state != log.LaneChangeState.off else "" if left_lane(model) else "no lane"
      why = no or busy or self.obstacle(sm, now, BEGIN_SPEED)
      self.free = None if why else now if self.free is None else self.free
      self.asked = now if self.hint else self.asked
      if now - self.asked > ASKED:
        if self.asked > -math.inf:
          cloudlog.warning(f"auto overtake: not begun, {why or 'not free for long enough'}")
        self.asked = -math.inf
      elif self.free is not None and now - self.free >= FREE_FOR:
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
        self.stop(why, now, bool(no))
      elif self.lit is not None and now - self.lit >= SIGNAL_TIME and self.unsure is None:
        cloudlog.warning("auto overtake: moves over")
        self.started, self.go, self.line0 = now, True, self.line
      return

    moving, late = state == log.LaneChangeState.laneChangeStarting, now - self.started
    back = not self.over
    if CS.rightBlinker or (no and back):
      self.stop("wheel, brake or stalk", now, True)
      return
    come = self.room(CS, now, False)
    if come and back:
      self.stop(come, now)
    elif not moving and late > START_TIME:
      self.stop("done", now)
    elif not self.over and self.line0 is not None and late > STUCK_TIME and self.moved() < STUCK:
      self.stop("does not move", now)
    else:
      if come and not self.watch:
        cloudlog.warning(f"auto overtake: too late to stop, {come}")
      self.watch = bool(come) and come != "no radar"
