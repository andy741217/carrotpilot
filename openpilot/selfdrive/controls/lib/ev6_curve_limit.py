"""What the EV6 with the ADAS harness does in a curve when the steering torque is at its limit, 330 above 11 m/s (hyundai/values.py, panda).

The limit stays as it is and so does the steering: the torque is always what the angle servo needs for the wheel. Only the planner brakes
gently, because the lateral acceleration goes with the square of the speed. The wheel lags behind the curve meanwhile, so the servo keeps its
torque up by itself and eases it only as the wheel arrives.
Off by default, the param Ev6CurveSlowdown (sunnylink, Steering) turns it on from the next start of the car.
"""
PARAM = "Ev6CurveSlowdown"
HIGH_SPEED = 11.0          # m/s, from here on the car gets 330 at most, below up to 384
AT_LIMIT = 326             # torque as sent to the car, of 330
ROOM, EASED = 300, 250     # no more braking below the first, below the second the speed may rise again
CURVE = 1.0                # m/s^2 to the side. Less is no curve: a rut, wind or a jerk of the wheel
BRAKE, BRAKE_JERK = -1.0, 3.0    # m/s^2, m/s^3: there in a third of a second, and never hard in a curve
RESUME_JERK, RESUMED = 0.8, 2.0  # m/s^3, m/s^2
EASED_TIME, BRAKE_TIME = 0.5, 6.0  # s


def read_enabled(params=None) -> bool:
  """Read once at the start, like the servo's own setting"""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    return bool(params.get_bool(PARAM))
  except Exception:  # params library from before the param existed
    return False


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
