"""Joining another lane: when we get slower, how much, and that we never get faster"""
import math
import unittest
from types import SimpleNamespace as Obj

from openpilot.sunnypilot.selfdrive.controls.lib import merge_gap as mg
from openpilot.sunnypilot.selfdrive.controls.lib import merge_speed as ms

NAN = math.nan


class Ramp:
  """others: [m from our front bumper to its middle, m to the left, m/s]"""
  def __init__(self, *others, v=22.0, right=False, signal=True):
    self.speed = ms.MergeSpeed(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    self.gap, self.others, self.v, self.a, self.t, self.right, self.signal = mg.MergeGap(), [list(o) for o in others], v, 0.0, 10.0, right, signal
    self.hardest, self.steepest = 0.0, 0.0

  def go(self, seconds):
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      for o in self.others:
        o[0] += (o[2] - self.v) * 0.05
      cars = [Obj(number=i, x=x, y=y, ahead=u, left=0.0, accel=0.0, sure=True) for i, (x, y, u) in enumerate(self.others)]
      self.gap.update(cars, self.v, 0.0, self.signal, True, self.t, right=self.right)
      show = self.gap.show or (0, NAN, NAN, NAN, NAN, NAN)
      merge = Obj(on=self.gap.show is not None, state=show[0], ahead=self.gap.front[0], aheadFaster=self.gap.front[1], besideFaster=self.gap.beside)
      self.speed.around.take(Obj(vehicles=(), front=True, corner=True, merge=merge), self.t)
      out = self.speed.decide(Obj(vEgo=self.v), self.a, self.t)
      want = min(out, 0.0) if out is not None else 0.0
      self.steepest = max(self.steepest, self.a - want)
      self.a = want
      self.hardest = min(self.hardest, want)
      self.v += want * 0.05
    return self


class TestMergeSpeed(unittest.TestCase):
  def test_behind_a_slower_one(self):
    for right, y in ((False, 3.5), (True, -3.5)):
      r = Ramp((45.0, y, 18.0), right=right).go(12)
      self.assertLess(r.hardest, -0.15)
      self.assertGreaterEqual(r.hardest, -ms.MOST)
      self.assertLessEqual(r.steepest, ms.JERK * 0.05 + 1e-6)
      self.assertAlmostEqual(r.v, 18.0, delta=1.2)
      self.assertGreater(r.others[0][0] - 2.1, 10.0)

  def test_one_beside_us(self):
    r = Ramp((-2.0, 3.5, 22.0)).go(12)
    self.assertEqual(round(r.hardest, 2), -ms.FALL_BACK)
    self.assertGreater(r.others[0][0], 4.0)           # he is ahead now
    self.assertGreaterEqual(r.v, 22.0 - ms.DOWN - 0.1)

  def test_when_nothing_is_done(self):
    for r in (Ramp((45.0, 3.5, 18.0), signal=False), Ramp((45.0, -3.5, 18.0)), Ramp((45.0, 3.5, 24.0)), Ramp((-40.0, 3.5, 32.0)), Ramp()):
      self.assertEqual(r.go(1.5).hardest, 0.0)

  def test_never_below_40(self):
    r = Ramp((-2.0, 3.5, 11.8), v=11.8).go(6)
    self.assertGreaterEqual(r.v, mg.MIN_SPEED)

  def test_the_pedal_and_an_error(self):
    s = ms.MergeSpeed(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    s.read, s.on, s.accel = 1e9, True, -0.5
    self.assertIsNone(s.update({"carState": Obj(vEgo=20.0, gasPressed=True)}, 0.0, 0.0))
    self.assertIsNone(s.accel)
    self.assertIsNone(s.update({}, 0.0, 0.0))
    self.assertFalse(s.supported)


if __name__ == "__main__":
  unittest.main()
