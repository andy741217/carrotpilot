import math
import numpy as np
from collections import deque

from openpilot.cereal import log
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.lateral import FRICTION_THRESHOLD, get_friction
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib import ev6_angle_servo, ev6_highway_damping, ev6_servo_learning
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.pid import PIDController

from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext import LatControlTorqueExt

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects the
# proportional gain is increased at low speeds by the PID controller.
# Additionally, there is friction in the steering wheel that needs
# to be overcome to move it at all, this is compensated for too.

KP = 0.8
KI = 0.15

INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

LP_FILTER_CUTOFF_HZ = 1.2
JERK_LOOKAHEAD_SECONDS = 0.19
JERK_GAIN = 0.3
LAT_ACCEL_REQUEST_BUFFER_SECONDS = 1.0
VERSION = 1

# EV6 harness: the 20 Hz curvature target reaches this 100 Hz loop as steps that the high low-speed P gain
# turns into torque jitter. The setpoint is read from the past, so the targets after it are already buffered
# and a symmetric window can round the steps without adding delay. Two 15 frame averages, 140 ms to each side.
EV6_SETPOINT_WEIGHTS = np.convolve(np.ones(15), np.ones(15)).tolist()


def is_ev6_harness(CP):
  # with the ADAS harness, with the ESCC and without it: the power steering gets the same torque
  harness_flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_LKA_STEER_MSG
  return CP.carFingerprint == CAR.KIA_EV6 and CP.flags & harness_flags == harness_flags


def smooth_setpoint(buffer, delay_frames, weights=EV6_SETPOINT_WEIGHTS):
  """Weighted mean around buffer[-delay_frames]. The window shrinks evenly when the delay is short, to stay centered."""
  center = len(weights) // 2
  half = min(center, delay_frames - 1, len(buffer) - delay_frames)
  window = weights[center - half:center + half + 1]
  total = sum(w * buffer[k - delay_frames] for w, k in zip(window, range(-half, half + 1), strict=True))
  return float(total / sum(window))


def torque_kp_schedule(CP):
  if not is_ev6_harness(CP):
    return [INTERP_SPEEDS, KP_INTERP]

  # Candidate for the EV6 Camera SCC harness. Preserve the original gains at highway speed.
  speeds = sorted(set(INTERP_SPEEDS + [7.0, 11.0]))
  baseline = np.interp(speeds, INTERP_SPEEDS, KP_INTERP)
  scale = np.interp(speeds, [7.0, 11.0], [0.9, 1.0])
  return [speeds, (baseline * scale).tolist()]


def exit_torque(torque, speed, target, measured, future, pressed):
  """Offline EV6 trial. Internal torque has the opposite sign to the logged output."""
  if pressed or not 3.0 < speed < 5.0 or torque * target >= 0.0:
    return torque
  direction = math.copysign(1.0, target)
  # Require same-direction demand, decreasing magnitude and measured overshoot.
  weight = min(1.0, (speed - 3.0) / 1.0, (5.0 - speed) / 0.3,
               (direction * future - 0.35) / 0.35, direction * (target - future) / 0.12,
               direction * (measured - target) / 0.12)
  return torque * (1.0 - 0.25 * max(0.0, weight))


class Ev6ExitTorqueRiseLimit:
  """Limit a new into-turn torque request while the EV6 is unwinding."""

  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.previous_torque = 0.0
    self.reversal_elapsed = 0.0
    self.previous_target = None
    self.previous_measured = None
    self.limited_magnitude = None
    self.minimum_target = None

  def update(self, torque, speed, target, measured, eligible):
    if not eligible or not 3.0 < speed < 6.0:
      self.reset()
      return torque

    target_magnitude = abs(target)
    measured_magnitude = abs(measured)
    into_turn = target * measured > 0.0 and torque * measured > 0.0 and measured_magnitude >= 0.005
    if self.limited_magnitude is not None:
      if not into_turn or target_magnitude > self.minimum_target + 0.002:
        self.limited_magnitude = None
        self.minimum_target = None
    elif (into_turn and self.previous_target is not None and self.previous_measured is not None and
          target * self.previous_target > 0.0 and measured * self.previous_measured > 0.0 and
          target_magnitude <= abs(self.previous_target) and measured_magnitude < abs(self.previous_measured) and
          target_magnitude < measured_magnitude and self.previous_torque * measured <= 0.0):
      self.limited_magnitude = 0.0
      self.reversal_elapsed = 0.0
      self.minimum_target = target_magnitude

    self.previous_torque = torque
    self.previous_target = target
    self.previous_measured = measured

    if self.limited_magnitude is None:
      return torque

    self.minimum_target = min(self.minimum_target, target_magnitude)
    self.reversal_elapsed += self.dt
    # Candidate for offline replay: ramp for 120 ms, then fade out over 120 ms.
    envelope = 1.5 * max(0.0, min(self.reversal_elapsed, 0.24 - self.reversal_elapsed))
    self.limited_magnitude = min(abs(torque), self.limited_magnitude + 1.5 * self.dt, envelope)
    return math.copysign(self.limited_magnitude, torque)


class LatControlTorque(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.ev6_exit_trial = CP.carFingerprint == "KIA_EV6"
    self.unshaped_torque_request = 0.0
    self.ev6_exit_rise_limit = Ev6ExitTorqueRiseLimit(dt) if self.ev6_exit_trial else None
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.lateral_accel_from_torque = CI.lateral_accel_from_torque()
    self.pid = PIDController(torque_kp_schedule(CP), KI, rate=1/self.dt)
    self.update_limits()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.lat_accel_request_buffer_len = int(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)
    self.lat_accel_request_buffer = deque([0.] * self.lat_accel_request_buffer_len , maxlen=self.lat_accel_request_buffer_len)
    self.lookahead_frames = int(JERK_LOOKAHEAD_SECONDS / self.dt)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)

    self.smooth_setpoint = is_ev6_harness(CP)
    servo_mode = ev6_angle_servo.read_mode() if is_ev6_harness(CP) else ev6_angle_servo.OFF
    self.angle_servo = ev6_angle_servo.AngleServo(dt) if servo_mode != ev6_angle_servo.OFF else None
    self.city_delay = self.angle_servo is not None and ev6_angle_servo.read_city_delay(CP)
    self.live_stiffness = ev6_servo_learning.live_stiffness() if self.angle_servo is not None else None
    self.servo_blend_speeds = ev6_angle_servo.blend_speeds(servo_mode)

    self.highway_damping = ev6_highway_damping.HighwayDamping(dt) if is_ev6_harness(CP) and ev6_highway_damping.enabled() else None

    self.extension = LatControlTorqueExt(self, CP, CP_SP, CI)

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, friction):
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction
    self.update_limits()

  def update_limits(self):
    self.pid.set_limits(self.lateral_accel_from_torque(self.steer_max, self.torque_params),
                        self.lateral_accel_from_torque(-self.steer_max, self.torque_params))

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay, *,
             freeze_integrator_for_shaping=False):
    # Override torque params from extension
    if self.extension.update_override_torque_params(self.torque_params):
      self.update_limits()

    if self.highway_damping is not None:
      desired_curvature = self.highway_damping.update(desired_curvature, CS.vEgo, active)

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
    measurement = measured_curvature * CS.vEgo ** 2
    future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
    self.lat_accel_request_buffer.append(future_desired_lateral_accel)

    if self.angle_servo is not None:
      if self.live_stiffness is not None:
        self.angle_servo.stiffness = self.live_stiffness.update()
      self.angle_servo.feed(math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll)))

    roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
    curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
    lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

    delay_frames = int(np.clip(lat_delay / self.dt + 1, 1, self.lat_accel_request_buffer_len))
    expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
    setpoint = smooth_setpoint(self.lat_accel_request_buffer, delay_frames) if self.smooth_setpoint else expected_lateral_accel
    error = setpoint - measurement

    lookahead_idx = int(np.clip(-delay_frames + self.lookahead_frames, -self.lat_accel_request_buffer_len+1, -2))
    raw_lateral_jerk = (self.lat_accel_request_buffer[lookahead_idx+1] - self.lat_accel_request_buffer[lookahead_idx-1]) / (2 * self.dt)
    desired_lateral_jerk = self.jerk_filter.update(raw_lateral_jerk)
    gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
    ff = gravity_adjusted_future_lateral_accel
    # latAccelOffset corrects roll compensation bias from device roll misalignment relative to car roll
    ff -= self.torque_params.latAccelOffset
    ff += get_friction(error + JERK_GAIN * desired_lateral_jerk, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)

    if not active:
      self.unshaped_torque_request = 0.0
      output_torque = 0.0
      if self.ev6_exit_rise_limit is not None:
        self.ev6_exit_rise_limit.reset()
      if self.angle_servo is not None:
        self.angle_servo.reset()
      pid_log.active = False
    else:
      # do error correction in lateral acceleration space, convert at end to handle non-linear torque responses correctly
      pid_log.error = float(error)

      freeze_integrator = steer_limited_by_safety or freeze_integrator_for_shaping or CS.steeringPressed or CS.vEgo < 5
      output_lataccel = self.pid.update(pid_log.error, speed=CS.vEgo, feedforward=ff, freeze_integrator=freeze_integrator)
      output_torque = self.torque_from_lateral_accel(output_lataccel, self.torque_params)

      # Lateral acceleration torque controller extension updates
      # Overrides pid_log.error and output_torque
      pid_log, output_torque = self.extension.update(CS, VM, self.pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
                                                     future_desired_lateral_accel, measurement, lateral_accel_deadzone, gravity_adjusted_future_lateral_accel,
                                                     desired_curvature, measured_curvature, steer_limited_by_safety, output_torque)

      if self.angle_servo is not None:
        freeze_servo = steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 4
        servo_delay = ev6_angle_servo.city_follow(delay_frames, CS.vEgo) if self.city_delay else delay_frames
        servo_torque, _ = self.angle_servo.update(CS.steeringAngleDeg - params.angleOffsetDeg, CS.vEgo, params.roll, servo_delay, freeze_servo)
        servo_weight = ev6_angle_servo.weight(CS.vEgo, self.servo_blend_speeds)
        output_torque = (1.0 - servo_weight) * output_torque - servo_weight * servo_torque

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))

      # Preserve the original saturation check and PID diagnostics.
      if self.angle_servo is None and self.ev6_exit_trial and not steer_limited_by_safety and not curvature_limited:
        output_torque = exit_torque(output_torque, CS.vEgo, setpoint, measurement,
                                    future_desired_lateral_accel, CS.steeringPressed)
      self.unshaped_torque_request = float(-output_torque)
      if self.angle_servo is None and self.ev6_exit_rise_limit is not None:
        # The downstream request/report mismatch is expected while card is slewing.
        # This limiter only attenuates the requested magnitude; card still enforces its limits.
        eligible = not (CS.steeringPressed or CS.steerFaultTemporary or CS.steerFaultPermanent or curvature_limited)
        # Restrict the candidate to the latter part of the unwind, not the initial steering release.
        eligible = eligible and abs(CS.steeringAngleDeg - params.angleOffsetDeg) <= 140.0
        output_torque = self.ev6_exit_rise_limit.update(output_torque, CS.vEgo, desired_curvature, measured_curvature, eligible)
      pid_log.output = float(-output_torque)

    # TODO left is positive in this convention
    return -output_torque, 0.0, pid_log
