"""What the EV6 with the ADAS harness does in a curve when the steering torque is at its limit, 330 above 11 m/s (hyundai/values.py, panda).

The limit stays as it is and so does the steering: the torque is always what the angle servo needs for the wheel. Only the planner brakes
gently, because the lateral acceleration goes with the square of the speed. The wheel lags behind the curve meanwhile, so the servo keeps its
torque up by itself and eases it only as the wheel arrives.
Off by default, the param Ev6CurveSlowdown (sunnylink, Steering) turns it on, together with the one for turns in town below, from the next start of the car.
"""
import math

PARAM = "Ev6CurveSlowdown"
OFF, SLOW, ALL = 0, 1, 3
# 2 also steered a little longer on the way out of a turn until 2027-01-01. The driver felt it in the steering, so it is gone and 2 is the same as 1
# ALL: also the speed into the turns of a route, navigation/corner_speed.py
HIGH_SPEED = 11.0          # m/s, from here on the car gets 330 at most, below up to 384
AT_LIMIT = 326             # torque as sent to the car, of 330
ROOM, EASED = 300, 250     # no more braking below the first, below the second the speed may rise again
CURVE = 1.0                # m/s^2 to the side. Less is no curve: a rut, wind or a jerk of the wheel
BRAKE, BRAKE_JERK = -1.0, 3.0    # m/s^2, m/s^3: there in a third of a second, and never hard in a curve
RESUME_JERK, RESUMED = 0.8, 2.0  # m/s^3, m/s^2
EASED_TIME, BRAKE_TIME = 0.5, 6.0  # s


# Turns in town, below 11 m/s. There the wheel has to go far and fast, and at full torque it cannot go faster: one measured turn was at
# full torque for 1.9 s from 17 km/h on, with the wheel up to 80 degrees behind. A slower car gives the wheel more time for the same metres.
# The model's steering request stays untouched: holding it until the wheel arrives made every simulated turn the same or worse.
TURN_LEAST = 15 / 3.6      # m/s, not slower for this. Parking is below it too
TURN_SOFT = 0.8            # 1/s: near that speed it brakes less and less, and from there on down it is no limit at all. Until 2027-01-01 the speed could
                           # not rise while the wheel was behind, and the slower the car the longer that lasts: it crept to a stop in a turn
TURN_LIMIT, TURN_ROOM = 0.95, 0.80  # share of the torque that there is
TURN_BEND = 60.0           # degrees that the model asks for. Less is no turn
TURN_BEHIND, TURN_ARRIVED = 25.0, 15.0  # degrees that the wheel is behind the model
TURN_SURE = 0.1            # s
TURN_BRAKE = -1.2          # m/s^2
TURN_EASED, TURN_HINT_REST = 0.3, 8.0  # s


def read_mode(params=None) -> int:
  """Read once at the start, like the servo's own setting. One switch for curves above 40 km/h and turns in town"""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    value = int(params.get(PARAM) or OFF)  # was on and off only: 1 keeps its meaning
  except Exception:  # params library from before the param existed
    return OFF
  return SLOW if value == 2 else value if value in (SLOW, ALL) else OFF


class CurveSlowdown:
  """The most acceleration that the planner may ask for, None when there is nothing to do."""
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.most, self.braked, self.eased, self.easing = None, 0.0, 0.0, False

  def update(self, sent, angle, curvature, speed, steering, driver, accel) -> float | None:
    """sent: torque that went to the car, left positive as the angle. driver: has the wheel. accel: the last request, to start from"""
    lateral = abs(curvature) * speed ** 2
    turning = steering and sent * angle > 0 and lateral > CURVE
    limited = turning and not driver and speed > HIGH_SPEED and abs(sent) >= AT_LIMIT
    if self.most is None:
      if not limited:
        return None
      self.most = min(accel, 0.0)
    if limited:
      self.easing = False
    self.eased = self.eased + self.dt if not turning or abs(sent) < EASED else 0.0
    self.easing = self.easing or self.eased >= EASED_TIME

    if self.easing:
      self.most += RESUME_JERK * self.dt
      if self.most > RESUMED:
        self.reset()
      return self.most
    brake = turning and not driver and speed > HIGH_SPEED and abs(sent) >= ROOM and self.braked < BRAKE_TIME
    self.braked += self.dt if brake else 0.0
    goal = BRAKE if brake else 0.0  # otherwise the speed only does not rise
    step = BRAKE_JERK * self.dt
    self.most += min(max(goal - self.most, -step), step)
    return self.most


def turn_torque(speed):
  """STEER_TARGET_MAX of hyundai/values.py: what a request of 1 is"""
  return 384 - 54 * min(max((speed - 7.0) / 4.0, 0.0), 1.0)


class TurnSlowdown:
  """The same for turns in town, where the wheel cannot keep up with the model. `hint`: only the driver can slow down, he should ease off."""
  def __init__(self, dt):
    self.dt = dt
    self.since_hint = TURN_HINT_REST
    self.reset()

  def reset(self):
    self.most, self.sure, self.braked, self.eased, self.easing = None, 0.0, 0.0, 0.0, False
    self.hint = False

  def update(self, sent, angle, behind, speed, steering, driver, can_brake, accel) -> float | None:
    """behind: degrees from the wheel to what the model asks, left positive as sent and angle. can_brake: openpilot has the pedals, else there is only
    the hint. driver: has the wheel"""
    self.hint = False
    self.since_hint += self.dt
    share, side = abs(sent) / turn_torque(speed), math.copysign(1.0, sent)
    into = steering and side * (angle + behind) > TURN_BEND and side * behind > 0  # not while the wheel comes back
    limited = into and not driver and TURN_LEAST < speed <= HIGH_SPEED and share >= TURN_LIMIT and side * behind > TURN_BEHIND
    self.sure = self.sure + self.dt if limited else 0.0
    sure = self.sure > TURN_SURE - self.dt / 2

    if not can_brake:
      if sure and self.since_hint >= TURN_HINT_REST:
        self.hint, self.since_hint = True, 0.0
      self.most, self.braked, self.eased, self.easing = None, 0.0, 0.0, False
      return None
    if speed <= TURN_LEAST:
      self.most, self.braked, self.eased, self.easing = None, 0.0, 0.0, False
      return None
    if self.most is None:
      if not sure:
        return None
      self.most = min(accel, 0.0)
    if sure:
      self.easing = False
    tight = into and share >= TURN_ROOM and side * behind > TURN_ARRIVED
    self.eased = 0.0 if tight else self.eased + self.dt
    self.easing = self.easing or self.eased >= TURN_EASED

    if self.easing:
      self.most += RESUME_JERK * self.dt
      if self.most > RESUMED:
        self.reset()
        return None
      return self.most
    brake = tight and not driver and self.braked < BRAKE_TIME
    self.braked += self.dt if brake else 0.0
    step = BRAKE_JERK * self.dt
    self.most += min(max((TURN_BRAKE if brake else 0.0) - self.most, -step), step)
    self.most = max(self.most, TURN_SOFT * (TURN_LEAST - speed))
    return self.most
