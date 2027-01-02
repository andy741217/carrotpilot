"""EV6: gets slower and waits at the junctions of our route by the rule of t_junction.py. Only with a route on the C4's own map: navd sends the junctions ahead
(route_junctions.py). The traffic comes from allAround, and how far we see from sight.py.

Ev6TJunction: 0 off, 1 show and log, 2 also slow down, 3 also stop for who comes, and stay until the driver presses the accelerator. 2 and 3 only where the
driver lets openpilot slow down for the route, and while it has the speed. It can only ask for less, and the accelerator always wins.

At a junction with a traffic light on the map it does nothing: the lights are for the driving model and the driver. The map doesn't have them all,
so one that the camera sees there counts as well (trafficLight).
"""
import math

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import turn_rate
from openpilot.selfdrive.navigation.route import INSTRUCTION_AGE, SLOW, next_turn
from openpilot.selfdrive.navigation.route_junctions import read_entries
from openpilot.sunnypilot.selfdrive.controls.lib import t_junction as rule
from openpilot.sunnypilot.selfdrive.controls.lib.sight import Sight

PARAM = "Ev6TJunction"
OFF, SHOW_IT, SLOW_DOWN, WAIT = 0, 1, 2, 3
DT = 0.05
BUMPER = 1.5             # m from the C4 to our front bumper
LOOK = 60.0              # m before the junction: from there on the radars are asked
FASTEST = 70 / 3.6       # m/s, for that
JUMP = 20.0              # m that a junction may be off from where it should be by now, else it is another one
QUEUE = 15.0             # m to somebody ahead whom we follow
IN_TURN = 45.0           # deg at the steering wheel: too late to get slower for the turn
JERK = 5.0               # m/s^3
LIGHT_SEEN, LIGHT_AGE = 1.0, 0.7  # s that the camera has to see a light, and that it may be old
BEYOND = 45.0            # m that it may hang behind the edge of the junction, as the distance is rough too. Farther it is that of the next one
BIG_ROAD = 60 / 3.6, 50 / 3.6  # m/s that one may come with on a road with more than two lanes, and on others


class Radars(Around):
  """allAround, and out of it how far we see"""
  def __init__(self):
    super().__init__()
    self.sight, self.v, self.turn = Sight(), 0.0, 0.0

  def take(self, data, t):
    super().take(data, t)
    self.sight.update(data.vehicles, list(data.still), self.v, self.turn, t)

  def forget(self):
    super().forget()
    self.sight = Sight()


class JunctionControl:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.long = CP.openpilotLongitudinalControl
    self.params, self.mode, self.read = Params(), OFF, -math.inf
    self.around = Radars()
    self.reset()

  def reset(self):
    self.rule, self.place = rule.TJunction(), None
    self.answer = self.junction = self.accel = None
    self.speed, self.holding, self.most, self.told = None, False, None, None
    self.lit = False  # the camera has seen a light at this junction

  def update(self, sm, events, a_prev, now) -> float | None:
    """20 times a second. Returns the most speed, m/s, or None. Then most is (the most acceleration, stand still), or None. An error here must never stop
    the planner"""
    self.most = None
    if not self.supported:
      return None
    try:
      if now - self.read > 3.0:
        self.read, mode = now, self.params.get(PARAM, return_default=True)
        self.mode = mode if mode in (SHOW_IT, SLOW_DOWN, WAIT) else OFF
      CS = sm["carState"]
      if self.mode == OFF or CS.gearShifter != car.CarState.GearShifter.drive:
        if self.around.sock is not None or self.answer is not None:
          self.around.forget()
          self.reset()
        return None
      return self.decide(sm, CS, events, a_prev, now)
    except Exception:
      cloudlog.exception("junction control failed, off for this drive")
      self.supported = False
      self.most = self.answer = None
      return None

  def ahead(self, sm, v, now):
    """(the next junction that matters, does the driver let us slow down). Where our road just goes on past a side road nothing is done: 30 km/h there, in a
    narrow street, braked at every lane of the open country road (rlogs of 2027-01-02, Nan 40)"""
    turn = next_turn(sm, now)  # None: no route, or old
    if turn is None:
      return None, False
    gone = BUMPER + max(v, 0.0) * min(max(now - sm.logMonoTime["navInstruction"] * 1e-9, 0.0), INSTRUCTION_AGE)
    found = [j._replace(at=j.at - gone) for j in read_entries(sm["navInstruction"])]
    return next((j for j in found if j.matters), None), turn[3] >= SLOW

  def decide(self, sm, CS, events, a_prev, now):
    v = CS.vEgo
    first, allowed = self.ahead(sm, v, now)
    driving = bool(self.long and sm["carControl"].longActive)
    allowed = allowed and driving
    self.follow(first, v)
    self.look(sm, first, v, now)

    if first is not None and first.at < LOOK and v < FASTEST:
      self.around.v, self.around.turn = v, turn_rate(v, CS.steeringAngleDeg)
      self.around.receive()
    elif self.around.sock is not None:
      self.around.forget()

    self.answer, self.junction = None, first
    speed = None
    if first is not None:
      self.answer = self.ask(sm, CS, first, now)
      speed = self.answer.speed
    if speed is not None and abs(CS.steeringAngleDeg) > IN_TURN:
      speed = max(speed, v)

    self.wait(CS, events, v, a_prev, allowed, driving)
    self.speed = speed if allowed and self.mode >= SLOW_DOWN else None
    self.tell()
    return self.speed

  def follow(self, first, v):
    """Another junction begins anew. In between it may be gone for a moment"""
    if first is None:
      self.place, self.lit = None, False
      return
    if self.place is not None and abs(first.at - (self.place - v * DT)) > JUMP:
      self.rule.reset()
      self.lit = False
    self.place = first.at

  def look(self, sm, first, v, now):
    """A light that the map does not have. Not while we stand there and wait: a mistake would let us go"""
    if first is None or self.lit or self.holding or v < rule.ROLLING or not 0.0 <= now - sm.logMonoTime["trafficLight"] * 1e-9 < LIGHT_AGE:
      return
    light = sm["trafficLight"]
    if light.state and light.since > LIGHT_SEEN and light.distance < first.at + BEYOND:
      self.lit = True
      cloudlog.info(f"junction: the camera sees a {light.state} light, {light.distance:.0f} m. The junction is at {first.at:.0f} m")

  @staticmethod
  def shape(j):
    return rule.Junction(j.at, j.at - j.before, 3, j.role, j.side or None, j.own_lanes, j.other_lanes)

  def ask(self, sm, CS, j, now):
    way = j.way
    if CS.leftBlinker != CS.rightBlinker:  # the driver goes somewhere else
      signal = rule.LEFT if CS.leftBlinker else rule.RIGHT
      way = signal if signal == way else None
    lead = sm["radarState"].leadOne
    alive = self.around.alive(now)
    return self.rule.decide(CS, self.shape(j), way, self.around if alive else None, now, rule.LIGHT if j.light or self.lit else None,
                            lead=bool(lead.present and lead.dRel < QUEUE), road_speed=BIG_ROAD[0 if j.other_lanes > 2 else 1],
                            sight=self.around.sight if alive else None)

  def wait(self, CS, events, v, a_prev, allowed, driving):
    """Brakes for who comes, and stays"""
    a = self.answer
    if self.mode != WAIT or not driving or CS.gasPressed or CS.brakePressed:
      self.holding, self.accel = False, None
      return
    if a is not None and allowed:
      self.holding = a.wait
    elif v >= rule.ROLLING:
      self.holding = False  # else the route was lost while we wait: that is no reason to go
    want = None
    if a is not None and allowed and a.state in (rule.YIELD, rule.HOLD):
      want = a.accel
    elif a is not None and allowed and a.state == rule.LATE:
      want = 0.0  # no faster toward him. The brakes are for the driver and cross_traffic.py
    if want is None:
      self.accel = None
    else:
      start = min(a_prev, 0.0) if self.accel is None else self.accel
      self.accel = max(want, start - JERK * DT) if want < start else min(want, start + JERK * DT)
    if self.holding:
      self.most = min(self.accel or 0.0, -0.5), True
      events.add(custom.OnroadEventSP.EventName.junctionWait)
    elif self.accel is not None:
      self.most = self.accel, False

  def tell(self):
    a = self.answer
    if a is None or a.state == self.told:
      return
    self.told = a.state
    j = self.junction
    cloudlog.info(f"junction: {a.state}, {a.why}. {j.role} {j.way}, edge in {j.at - j.before:.0f} m, view {a.view}, extra {a.extra:.1f} s")

  def fill(self, out):
    """For the log and the phone page: what it thinks, whatever the mode is"""
    out.mode = self.mode
    a, j = self.answer, self.junction
    if a is None or j is None:
      return
    out.on, out.state, out.why = True, a.state, a.why
    out.role, out.way, out.light = j.role, j.way, j.light or self.lit
    out.distance, out.edge = j.at, j.at - j.before
    for name, value in (("speed", a.speed), ("accel", a.accel), ("need", a.need), ("seen", a.seen), ("view", a.view), ("arrives", a.arrives)):
      setattr(out, name, math.nan if value is None else value)
    out.extra, out.side = a.extra, a.side or ""
    out.acts = self.speed is not None or self.most is not None
    out.waits = self.holding
