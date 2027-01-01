"""Offline tests for turns in town: slower when the wheel cannot keep up (TurnSlowdown in ev6_curve_limit.py), and out of the turn no earlier than the
model's own path (TurnExit in ev6_angle_servo.py)."""
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.ev6_angle_servo import EXIT_MOST, TurnExit
from openpilot.selfdrive.controls.lib.ev6_curve_limit import RESUMED, TURN_BRAKE, TURN_HINT_REST, TURN_LEAST, CurveSlowdown, TurnSlowdown, turn_torque

DT = 0.05
# One left turn, every 0.25 s from the plot of a drive: model, wheel (degrees), share of the torque, km/h
TURN = [(13, 6, .09, 24), (20, 13, .14, 23), (53, 31, .27, 20), (97, 52, .74, 18), (139, 87, 1, 16), (198, 131, 1, 14), (247, 171, 1, 14), (279, 203, 1, 13),
        (316, 234, 1, 13), (337, 270, 1, 12), (335, 300, 1, 12), (338, 327, .99, 12), (349, 350, .63, 12), (310, 354, .27, 12), (276, 348, -.38, 12),
        (236, 309, -.73, 12), (187, 253, -.43, 13), (155, 205, -.55, 13), (127, 161, -.25, 14), (87, 132, -.24, 15), (59, 96, -.43, 15), (48, 60, -.04, 16),
        (30, 58, -.42, 16), (15, 53, -.76, 17), (8, 43, -.83, 17), (0, 33, -.86, 18), (-4, 15, -.54, 18), (-1, 3, -.21, 18), (2, -2, -.03, 19)]


def replay(side=1, can_brake=True):
  slowdown, out = TurnSlowdown(DT), []
  rows = np.array(TURN, dtype=float)
  old, new = np.arange(len(rows)) * 0.25, np.arange(0, (len(rows) - 1) * 0.25, DT)
  for model, wheel, share, speed in zip(*(np.interp(new, old, column) for column in rows.T), strict=True):
    speed = (speed + 5) / 3.6  # it was driven at 14, where nothing brakes any more
    out.append((slowdown.update(side * share * turn_torque(speed), side * wheel, side * (model - wheel), speed, True, False, can_brake, 0.3), slowdown.hint))
  return new, out


class TestTurnSlowdown(unittest.TestCase):
  def step(self, slowdown, seconds, sent=384, angle=120.0, behind=50.0, speed=7.0, steering=True, driver=False, can_brake=True, accel=0.4):
    return [slowdown.update(sent, angle, behind, speed, steering, driver, can_brake, accel) for _ in range(round(seconds / DT))]

  def test_brakes_gently(self):
    for side in (1, -1):
      out = self.step(TurnSlowdown(DT), 1, side * 384, side * 120, side * 50)
      self.assertIsNone(out[0])
      self.assertLess(out[1], 0.0)
      self.assertEqual(min(out[1:]), TURN_BRAKE)
      self.assertGreaterEqual(min(np.diff(out[1:])), -0.151)

  def test_not_without_a_reason(self):
    for change in ({"sent": 340}, {"behind": 20.0}, {"angle": 5.0, "behind": 30.0}, {"speed": 2.0}, {"speed": 11.5}, {"steering": False}, {"driver": True},
                   {"sent": -384, "angle": 300.0, "behind": -80.0}):  # the last one: the wheel comes back at full torque
      self.assertEqual(set(self.step(TurnSlowdown(DT), 1, **change)), {None}, change)

  def test_not_slower_than_walking(self):
    slowdown = TurnSlowdown(DT)
    speed = 5.0
    for _ in range(200):
      speed += (slowdown.update(384, 120, 50, speed, True, False, True, 0.0) or 0.0) * DT
    self.assertGreater(speed, TURN_LEAST - 0.3)

  def test_never_to_a_stop(self):
    """The slower the car, the farther the wheel is behind: with nothing but this limit, a car that loses speed by itself and one that answers late"""
    for start in (8.0, 5.0, 3.0, 2.0, 0.0):
      for late in (0, 6, 12):
        slowdown, speed, asked, low = TurnSlowdown(DT), start, [0.0] * (late + 1), 99.0
        for i in range(600):
          most = slowdown.update(384, 120, 80, speed, True, False, True, asked[-1])
          asked.append(0.6 if most is None else min(most, 0.6))
          speed = max(0.0, speed + (asked[-1 - late] - 0.15) * DT)
          if i > 250:
            low = min(low, speed)
        self.assertGreater(low, 13 / 3.6, (start, late))

  def test_goes_on_slowly_when_the_wheel_is_there(self):
    slowdown = TurnSlowdown(DT)
    self.step(slowdown, 1)
    out = self.step(slowdown, 6, sent=200, behind=5.0)
    numbers = [x for x in out if x is not None]
    self.assertLessEqual(max(np.diff(numbers)), 0.151)
    self.assertLessEqual(max(numbers), RESUMED)
    self.assertIsNone(out[-1])

  def test_ends_by_itself(self):
    slowdown = TurnSlowdown(DT)
    self.assertAlmostEqual(self.step(slowdown, 9)[-1], 0.0)
    slowdown = TurnSlowdown(DT)
    self.step(slowdown, 1)
    self.assertAlmostEqual(self.step(slowdown, 1, driver=True)[-1], 0.0)

  def test_hint_while_the_driver_has_the_pedals(self):
    slowdown, hints = TurnSlowdown(DT), 0
    for _ in range(round(TURN_HINT_REST / DT) - 5):
      self.assertIsNone(slowdown.update(384, 120, 50, 7.0, True, False, False, 0.4))
      hints += slowdown.hint
    self.assertEqual(hints, 1)
    self.step(slowdown, 0.3)
    self.assertFalse(slowdown.hint)
    self.assertIsNotNone(slowdown.most)  # foot off the pedal: it brakes

  def test_measured_turn(self):
    for side in (1, -1):
      t, out = replay(side)
      braking = [x for x, (most, _) in zip(t, out, strict=True) if most is not None and most < -0.5]
      self.assertTrue(0.75 < braking[0] < 1.5, braking[0])
      self.assertLess(braking[-1], 3.75)  # not while the wheel comes back
      self.assertEqual(sum(hint for _, hint in out), 0)
      self.assertEqual(sum(hint for _, hint in replay(side, False)[1]), 1)

  def test_from_one_speed_range_into_the_other(self):
    both, speed, accel, out = (CurveSlowdown(DT), TurnSlowdown(DT)), 13.0, 0.3, []  # the planner runs both behind one switch
    for _ in range(round(8 / DT)):
      sent = 330 if speed > 11 else 384
      most = [both[0].update(sent, 80.0, 0.03, speed, True, False, accel), both[1].update(sent, 80.0, 40.0, speed, True, False, True, accel)]
      accel = min([0.3] + [x for x in most if x is not None])
      out.append(accel)
      speed += accel * DT
    self.assertLess(speed, 7.0)
    self.assertLess(max(out[10:round(5 / DT)]), 0.01)  # it never speeds up in between
    self.assertGreaterEqual(min(out), TURN_BRAKE)


class TestTurnExit(unittest.TestCase):
  # a right turn from an rlog, every 0.25 s from 30.0 s: what the model asks and what its path needs, degrees
  ASKED = [197, 198, 197, 190, 179, 156, 130, 92, 41, 10, 7, 11]
  PATH = [203, 210, 207, 205, 218, 205, 180, 160, 114, 50, 0, -5]

  def drive(self, asked, path, speed=4.5, active=True):
    turn_exit = TurnExit()
    return np.array([turn_exit.update(float(a), float(p), speed, active) for a, p in zip(asked, path, strict=True)])

  def series(self, values, side=1):
    return side * np.interp(np.arange(0, (len(values) - 1) * 0.25, DT), np.arange(len(values)) * 0.25, values)

  def test_measured_turn(self):
    for side in (1, -1):
      asked, path = self.series(self.ASKED, side), self.series(self.PATH, side)
      extra = self.drive(asked, path) * side
      self.assertGreater(extra.max(), 25.0)
      self.assertLessEqual(extra.max(), EXIT_MOST)
      self.assertGreaterEqual(extra.min(), 0.0)
      self.assertEqual(np.abs(extra[:10]).max(), 0.0)  # not on the way in
      self.assertEqual(extra[-5:].max(), 0.0)  # all gone once the path is straight
      more = extra > 1.0
      self.assertLess((extra - np.maximum((path - asked) * side, 0.0))[more].max(), 12.0)  # not past the path, but for the step back

  def test_left_alone(self):
    turn = np.concatenate([np.linspace(0, 200, 40), np.full(20, 200), np.linspace(200, 0, 40)])
    self.assertEqual(np.abs(self.drive(turn, turn)).max(), 0.0)  # both agree
    self.assertEqual(np.abs(self.drive(turn, turn * 0.8)).max(), 0.0)  # the path is straighter
    self.assertEqual(np.abs(self.drive(turn * 0.2, turn * 0.25)).max(), 0.0)  # a bend
    self.assertEqual(np.abs(self.drive(-turn, turn)).max(), 0.0)  # the other way
    asked, path = self.series(self.ASKED), self.series(self.PATH)
    for change in ({"speed": 2.4}, {"speed": 11.1}, {"active": False}):
      self.assertEqual(np.abs(self.drive(asked, path, **change)).max(), 0.0, change)
    self.assertEqual(self.drive([float("nan")] * 3, [100.0] * 3).max(), 0.0)

  def test_does_not_jump(self):
    asked, path = np.r_[np.full(20, 200.0), np.full(20, 120.0), np.full(20, 0.0)], np.r_[np.full(40, 200.0), np.full(20, 0.0)]
    self.assertLessEqual(np.abs(np.diff(self.drive(asked, path))).max(), 10.001)


if __name__ == "__main__":
  unittest.main()
