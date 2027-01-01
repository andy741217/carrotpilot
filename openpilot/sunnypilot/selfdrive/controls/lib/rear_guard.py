"""EV6: openpilot does not start a lane change while a car comes up from behind in the lane it wants to go to.

It only holds back. A lane change that has started goes on, the driver can always steer himself, and without the corner radars everything is as it
was before: the car's own blind spot warning alone.

The distance is that of UN R171 (systems that change lanes with a driver): the car behind reacts after 1.4 s, then brakes with 3 m/s^2, and stays
1 s behind us. What it cannot know: a car or motorcycle that no radar reports. In town the corner radars found faster cars from up to 95 m on
(2026-12-31), for one that is 60 km/h faster at our 110 km/h the distance is 100 m. The highway is not checked yet.
"""
import math

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import REAR, Around
from openpilot.selfdrive.car.moving import turn_rate

PARAM = "Ev6RearGuard"
REACTS, BRAKES, STAYS = 1.4, 3.0, 1.0  # s, m/s^2, s
CLOSEST = 8.0            # m between the cars, also when the other one is slower
LANE = 1.6, 5.4          # m to the side
WIDER = 0.02             # m per m of distance behind us, on both sides
CARS = 8.9               # m that a point behind us (the rear bumper, from our front bumper) is nearer than it says: both cars' lengths
STANDING = 5.0           # m/s over ground, slower things are the roadside
STRAIGHT, NEAR = 1 / 500, 40.0  # 1/m and m: in a sharper bend nobody knows which lane is ours further back
SURE, HOLD = 0.1, 0.7    # s that a car is seen before it counts, and still counts when it is gone
SPEEDS_UP = 2.5          # m/s^2 that we believe


def needed(v_rel, v_ego) -> float:
  """m between the two cars at the start. v_rel: how much faster the other one is"""
  faster = max(v_rel, 0.0)
  return max(v_rel * REACTS + faster ** 2 / (2 * BRAKES) + v_ego * STAYS, CLOSEST)


def too_close(vehicles, v_ego, steering_deg) -> tuple[bool, bool]:
  """vehicles: of allAround. Is there one in the left lane, in the right lane, that is too close behind us"""
  bend = turn_rate(v_ego, steering_deg) / max(v_ego, 1.0)
  sides = [False, False]
  for k in vehicles:
    d = k.x - REAR
    if not k.sure or d >= 0.0 or k.ahead < STANDING or (abs(bend) > STRAIGHT and d < -NEAR):
      continue
    lateral = k.y - bend * d ** 2 / 2
    room = WIDER * -d
    v = k.ahead - v_ego + min(max(k.accel, 0.0), SPEEDS_UP) * REACTS  # as fast as it will be when its driver reacts
    if LANE[0] - min(room, 0.8) < abs(lateral) < LANE[1] + room and -d - CARS < needed(v, v_ego):
      sides[0 if lateral > 0 else 1] = True
  return sides[0], sides[1]


class RearGuard:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.on, self.read = Params(), False, -math.inf
    self.around = Around()
    self.left = self.right = False
    self.reset()

  def reset(self):
    self.since, self.until = [None, None], [-math.inf, -math.inf]
    self.left = self.right = False

  def update(self, CS, now):
    """20 times a second. now: monotonic s. An error here must never stop the driving model"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      # only while a lane change is wanted, the rest of the time it costs nothing
      if self.on and CS.leftBlinker != CS.rightBlinker:
        self.receive()
        self.decide(CS, now)
      else:
        self.around.forget()
        self.reset()
    except Exception:
      cloudlog.exception("rear guard failed, off for this drive")
      self.supported = False
      self.reset()

  def receive(self):
    self.around.receive()

  def decide(self, CS, now):
    seen = too_close(self.around.vehicles, CS.vEgo, CS.steeringAngleDeg) if self.around.alive(now) else (False, False)
    for i, close in enumerate(seen):
      self.since[i] = None if not close else now if self.since[i] is None else self.since[i]
      if close and now - self.since[i] >= SURE - 1e-6:
        self.until[i] = now + HOLD
    self.left, self.right = (now < until for until in self.until)
