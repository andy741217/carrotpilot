from datetime import datetime, timedelta, timezone

from openpilot.common.constants import CV

LOCAL_TZ = timezone(timedelta(hours=8))  # the device clock is UTC
MIN_DURATION = 1.0  # s, shorter activations are not worth a summary
MIN_BRAKING = 0.1   # m/s^2, less than this is not slowing down


class CurveSummary:
  """One line per curve for sunnylink: speed at the start and at the lowest point, and who slowed the car.

  e2e = driving model, CMB = curve max braking (Smart Cruise Vision), lead = car ahead or radar, cruise = set speed
  """

  def __init__(self, params, dt: float):
    self.params = params
    self.dt = dt
    self._reset()

  def _reset(self) -> None:
    self.duration = 0.
    self.v_start = 0.
    self.v_min = 0.
    self.braking: dict[str, list[float]] = {}  # who -> [speed taken off, strongest braking]

  def update(self, active: bool, v_ego: float, a_target: float, who: str) -> None:
    if active:
      if self.duration == 0.:
        self.v_start = self.v_min = v_ego
      self.duration += self.dt
      self.v_min = min(self.v_min, v_ego)
      if a_target < -MIN_BRAKING:
        entry = self.braking.setdefault(who, [0., 0.])
        entry[0] -= a_target * self.dt
        entry[1] = min(entry[1], a_target)
    elif self.duration > 0.:
      if self.duration >= MIN_DURATION:
        self.params.put("CurveVisionLastCurve", self.text())  # one non-blocking write per curve
      self._reset()

  def text(self) -> str:
    # the one that took off the most speed comes first
    who = sorted(self.braking.items(), key=lambda b: -b[1][0])
    parts = [f"{name} {a_min:.1f}" for name, (_, a_min) in who] or ["no braking"]
    return " | ".join([f"{datetime.now(LOCAL_TZ):%H:%M}", f"{self.v_start * CV.MS_TO_KPH:.0f} -> {self.v_min * CV.MS_TO_KPH:.0f} km/h", *parts])
