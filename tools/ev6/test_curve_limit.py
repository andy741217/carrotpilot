"""Offline tests: what happens in a curve when the steering torque is at 330 (selfdrive/controls/lib/ev6_curve_limit.py)."""
import math
import re
import unittest
from pathlib import Path

import numpy as np

from openpilot.selfdrive.controls.lib import ev6_angle_servo as servo
from openpilot.selfdrive.controls.lib.ev6_curve_limit import ALL, AT_LIMIT, BRAKE, EASED, OFF, ROOM, SLOW, SLOW_AND_EXIT, CurveSlowdown, read_mode

DT = 0.05
LIMIT = 330


def drive(speed=22.0, seconds=14.0, radius=150.0, straight=8.0, stiffness=2.4, slow=True, side=1, driver=lambda t: False, wish=0.3):
  """A curve that needs more torque than there is: servo, card's limits, the EPS of steer_fit with more stiffness, and the planner's request"""
  s, slowdown = servo.AngleServo(), CurveSlowdown(DT)
  angle = rate = accel = sent = 0.0
  torques, log = [0.0] * 10, []
  for i in range(int(seconds * 100)):
    t = i / 100
    bend = min(max(t - 1, 0) / 1.5, 1) * (1 - min(max(t - straight, 0) / 1.5, 1)) / radius * side
    bend = float(np.clip(bend, -3.0 / speed ** 2, 3.0 / speed ** 2))  # as controlsd does
    to_angle = math.degrees(2.95 * 15.1 * (1 + speed ** 2 / 900))
    s.feed(bend * to_angle)
    freeze = abs(sent - torques[-1]) > 0.01 or driver(t)
    torque, _ = s.update(round(angle, 1), speed, 0.0, 31, freeze)
    most = 384 if speed < 11 else 330
    up, down = (10, 10) if speed < 11 else (2, 3)
    last, want = sent * LIMIT, torque * (384 - 54 * min(max((speed - 7) / 4, 0), 1))
    size = up if abs(want) > abs(last) and want * last >= 0 else down
    counts = float(np.clip(np.clip(want, last - size, last + size), -most, most))
    sent = counts / LIMIT
    torques.append(sent)
    k, c, f = (np.interp(speed, servo.SPEEDS, table) for table in (servo.STIFFNESS, servo.VISCOUS, servo.FRICTION))
    for _ in range(4):
      drag = f * math.tanh(rate / 1.5) / rate if abs(rate) > 1e-6 else f / 1.5
      rate = (rate + 0.0025 * (torques[-11] - k * stiffness * angle) / 0.0006) / (1 + 0.0025 * (c + drag) / 0.0006)
      angle += 0.0025 * rate
    if i % 5 == 0:
      request = slowdown.update(counts, angle, angle / to_angle, speed, True, driver(t), accel) if slow else None
      accel = wish if request is None else min(wish, request)
    speed = max(speed + accel * 0.01, 1.0)
    log.append((t, speed, accel, counts, angle, bend * to_angle, angle / to_angle * speed ** 2))
  return np.array(log).T


class TestSlowdown(unittest.TestCase):
  def step(self, limit, seconds, sent=330, angle=30.0, curvature=0.006, speed=22.0, steering=True, driver=False, accel=0.4):
    return [limit.update(sent, angle, curvature, speed, steering, driver, accel) for _ in range(round(seconds / DT))]

  def test_brakes_at_once_and_gently(self):
    for sent, angle in ((330, 30.0), (-330, -30.0)):
      out = self.step(CurveSlowdown(DT), 1, sent, angle)
      self.assertLess(out[0], -0.1)  # the first 50 ms
      self.assertEqual(out[-1], BRAKE)
      self.assertGreaterEqual(min(out), BRAKE)
      self.assertGreaterEqual(min(np.diff(out)), -0.151)

  def test_not_without_a_reason(self):
    for change in ({"sent": 300}, {"curvature": 0.001}, {"angle": -30.0}, {"speed": 10.0}, {"steering": False}, {"driver": True}):
      self.assertEqual(set(self.step(CurveSlowdown(DT), 1, **change)), {None}, change)

  def test_goes_on_until_there_is_room(self):
    limit = CurveSlowdown(DT)
    self.step(limit, 1)
    self.assertEqual(self.step(limit, 0.5, sent=ROOM + 10)[-1], BRAKE)  # below 330, still tight
    self.assertAlmostEqual(self.step(limit, 0.5, sent=ROOM - 10)[-1], 0.0)  # room again: holds the speed
    out = self.step(limit, 0.45, sent=EASED - 20)
    self.assertAlmostEqual(out[-1], 0.0)  # not faster yet
    out = self.step(limit, 5, sent=100)
    self.assertLess(max(x for x in out[:10] if x is not None), 0.45)  # then slowly
    self.assertIsNone(out[-1])

  def test_ends_by_itself(self):
    limit = CurveSlowdown(DT)
    out = self.step(limit, 8)
    self.assertEqual((out[100], out[-1]), (BRAKE, 0.0))  # 6 s at most
    limit = CurveSlowdown(DT)
    self.step(limit, 1)
    self.assertAlmostEqual(self.step(limit, 1, driver=True)[-1], 0.0)
    limit = CurveSlowdown(DT)
    self.step(limit, 1)
    self.assertAlmostEqual(self.step(limit, 1, speed=10.9, curvature=0.02)[-1], 0.0)  # 384 from here on


class TestTogether(unittest.TestCase):
  def test_the_curve_is_kept_better(self):
    for side in (1, -1):
      t, _, _, torque, angle, target, _ = drive(slow=False, side=side)
      late = (t > 5) & (t < 7.9)
      before = np.abs(target - angle)[late].mean()
      self.assertGreaterEqual(abs(torque).max(), AT_LIMIT)
      t, _, accel, torque, angle, target, _ = drive(side=side)
      after = np.abs(target - angle)[late].mean()
      self.assertLess(after, before * 0.85)
      self.assertGreaterEqual(accel.min(), BRAKE)
      self.assertLess(np.max((angle - target)[t < 8] * side), 2.0)  # not into the inside of the curve
      self.assertLess(abs(angle[-1]), 2.0)
      self.assertLess(np.max(-angle[t > 9] * side), 4.0)

  def test_braking_does_not_let_go_of_the_wheel(self):
    for stiffness in (1.9, 2.4, 3.0):
      t, _, accel, torque, angle, target, _ = drive(stiffness=stiffness)
      behind = (accel < -0.5) & (target - angle > 3) & (t < 7.5)
      self.assertGreater(behind.sum(), 50)
      self.assertGreater(torque[behind].min(), 270)
      self.assertGreater(np.diff(angle[(accel < -0.5) & (t < 7.5)]).min(), -0.05)  # it does not turn back

  def test_other_cars_and_curves(self):
    for speed, radius, stiffness in ((13.0, 55.0, 1.4), (13.0, 55.0, 1.7), (17.0, 100.0, 1.9), (17.0, 100.0, 2.6), (22.0, 150.0, 3.0), (30.0, 290.0, 2.0)):
      t, _, accel, torque, angle, target, _ = drive(speed, radius=radius, stiffness=stiffness, seconds=16)
      with self.subTest(speed=speed, stiffness=stiffness):
        self.assertGreaterEqual(abs(torque).max(), AT_LIMIT)
        self.assertGreaterEqual(accel.min(), BRAKE)
        self.assertLess(np.max((angle - target)[t < 8]), 2.0)
        self.assertLess(np.ptp(angle[t > 14]), 1.0)
        self.assertLess(np.max(-angle), 4.0)

  def test_an_ordinary_curve_is_left_alone(self):
    with_it, without = drive(stiffness=1.0, radius=250.0), drive(stiffness=1.0, radius=250.0, slow=False)
    np.testing.assert_array_equal(with_it, without)

  def test_setting(self):
    class Params:
      def __init__(self, value):
        self.value = value

      def get(self, key):
        if self.value == "unknown":
          raise KeyError(key)
        return self.value
    for value, mode in ((None, OFF), (0, OFF), (1, SLOW), (2, SLOW_AND_EXIT), (3, ALL), (4, OFF), ("unknown", OFF)):
      self.assertEqual(read_mode(Params(value)), mode, value)
    keys = (Path(__file__).resolve().parents[2] / "openpilot/common/params_keys.h").read_text()
    self.assertRegex(keys, re.escape('{"Ev6CurveSlowdown", {PERSISTENT | BACKUP, INT, "0"}}'))


if __name__ == "__main__":
  unittest.main()
