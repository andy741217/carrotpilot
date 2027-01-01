"""Offline tests for turns in town: slower when the wheel cannot keep up (TurnSlowdown in ev6_curve_limit.py)."""
import unittest

import numpy as np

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


if __name__ == "__main__":
  unittest.main()
