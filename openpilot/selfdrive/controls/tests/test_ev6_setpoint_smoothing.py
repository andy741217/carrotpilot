from types import SimpleNamespace

import numpy as np

from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.latcontrol_torque import is_ev6_harness, smooth_setpoint

HARNESS = HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_LKA_STEER_MSG


class TestEv6SetpointSmoothing(OpenpilotTestCase):
  def test_only_on_the_ev6_harness(self):
    self.assertTrue(is_ev6_harness(SimpleNamespace(carFingerprint=CAR.KIA_EV6, flags=int(HARNESS))))
    without_escc = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertTrue(is_ev6_harness(SimpleNamespace(carFingerprint=CAR.KIA_EV6, flags=without_escc)))
    self.assertFalse(is_ev6_harness(SimpleNamespace(carFingerprint=CAR.KIA_EV6, flags=int(HyundaiFlags.CANFD))))
    self.assertFalse(is_ev6_harness(SimpleNamespace(carFingerprint=CAR.HYUNDAI_IONIQ_5, flags=int(HARNESS))))

  def test_no_added_delay(self):
    # a steady ramp comes out unchanged, a delayed filter would lag behind it
    ramp = [0.01 * i for i in range(100)]
    for delay_frames in (1, 2, 5, 31, 41, 95, 100):
      self.assertAlmostEqual(smooth_setpoint(ramp, delay_frames), ramp[-delay_frames])

  def test_rounds_model_steps(self):
    t = np.arange(0, 6, 0.01)
    stairs = np.repeat(np.sin(t)[::5], 5)
    raw, smooth = [], []
    for i in range(100, len(t)):
      buffer = stairs[i - 100:i].tolist()
      raw.append(buffer[-31])
      smooth.append(smooth_setpoint(buffer, 31))
    self.assertLess(np.abs(np.diff(smooth)).max(), np.abs(np.diff(raw)).max() / 3)

  def test_stays_within_the_targets(self):
    step = [0.] * 60 + [1.] * 40
    out = [smooth_setpoint(step, d) for d in range(1, 101)]
    self.assertTrue(0. <= min(out) and max(out) <= 1. + 1e-9)
