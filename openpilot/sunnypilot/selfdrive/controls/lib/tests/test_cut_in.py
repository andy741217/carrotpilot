"""Cut-ins: who counts as one, that only a slower car matters, and that it never brakes hard."""
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import cut_in as ci

KPH = 1 / 3.6
X = np.linspace(0, 100, 33)


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure)


class Drive:
  def __init__(self, speed=90, bend=0.0, noise=0.0, lead=None, **car):
    self.CS = Obj(**({"vEgo": speed * KPH, "leftBlinker": False, "rightBlinker": False, "steeringAngleDeg": 0.0} | car))
    curve = bend * X ** 2 / 2
    self.sm = {"carState": self.CS, "radarState": Obj(leadOne=Obj(present=lead is not None, dRel=lead or 0.0)),
               "modelV2": Obj(laneLines=[Obj(x=X, y=curve + y) for y in (-5.2, -1.75, 1.75, 5.2)], laneLineProbs=[0.8] * 4)}
    with mock.patch.object(ci, "Params"):
      self.hint = ci.CutIn(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    self.hint.params.get_bool.return_value = True
    self.hint.receive = lambda: None
    self.random, self.noise, self.t, self.bend = np.random.default_rng(1), noise, 100.0, bend

  def see(self, vehicles):
    self.hint.around.take(Obj(vehicles=vehicles, front=True, corner=True), self.t)

  def go(self, d=25.0, y=3.5, faster=-15, across=0.0, seconds=4.0, until=0.0, number=40):
    """A car that moves over with `across` m/s until it is `until` m from the middle. Returns the accelerations"""
    out, side = [], np.sign(y)
    for _ in range(round(seconds / 0.05)):
      self.t += 0.05
      d += faster * KPH * 0.05
      vy = -side * across if abs(y) > until else 0.0
      y += vy * 0.05
      road = -self.bend * d ** 2 / 2
      turn = ci.turn_rate(self.CS.vEgo, self.CS.steeringAngleDeg)
      self.see([vehicle(d, y + road + self.random.normal(0, self.noise), self.CS.vEgo + faster * KPH,
                        vy + turn * (d + 2.1 + ci.AXLE) + self.random.normal(0, self.noise), number=number)])
      out.append(self.hint.update(self.sm, 0.0, self.t))
    return out


def braked(out):
  return [a for a in out if a is not None]


class TestCutIn(unittest.TestCase):
  def test_a_slower_car_moves_over(self):
    for y in (3.5, -3.5):
      for d in (25.0, 8.0):  # also right beside our front, where only the corner radars look
        out = Drive().go(d=d, y=y, across=1.0, faster=-15 if d > 10 else -4)
        self.assertTrue(braked(out), (y, d))
        first = next(i for i, a in enumerate(out) if a is not None) * 0.05
        self.assertLess(3.5 - 1.0 * first, 2.7 + 0.5)          # it reacts while the car is still in its own lane
        self.assertGreater(3.5 - 1.0 * first, 1.75)
        self.assertGreaterEqual(min(braked(out)), -ci.MOST)
        self.assertLess(min(braked(out)), -0.2)

  def test_speed_counts(self):
    for faster in (0, 5, 20):  # as fast as we are, or it pulls away
      self.assertFalse(braked(Drive().go(faster=faster, across=1.0)), faster)
    gentle, hard = (min(braked(Drive().go(d=40.0, faster=f, across=1.0))) for f in (-8, -30))
    self.assertGreater(gentle, hard)

  def test_stays_in_its_lane(self):
    for noise in (0.0, 0.05, 0.1):
      for y in (3.5, -3.5, 2.6):
        self.assertFalse(braked(Drive(noise=noise).go(y=y, seconds=20, faster=-2)), (noise, y))
    self.assertFalse(braked(Drive().go(y=3.8, across=0.8, until=2.8)[:12]))   # a short sway in its lane

  def test_a_bend_is_no_cut_in(self):
    for bend in (1 / 400, -1 / 400, 1 / 200):
      self.assertFalse(braked(Drive(bend=bend).go(d=45.0, faster=-20, seconds=5)), bend)

  def test_what_does_not_matter(self):
    slow = {"across": 1.0}
    self.assertFalse(braked(Drive(speed=25).go(faster=-5, **slow)))
    self.assertFalse(braked(Drive(leftBlinker=True).go(**slow)))
    self.assertFalse(braked(Drive(lead=15.0).go(d=40.0, faster=-3, **slow)))  # behind the car we follow
    for what in ({"sure": False}, {"sources": 0}):  # a glimpse, and one that nobody sees now
      drive = Drive()
      see = drive.see
      drive.see = lambda vehicles, see=see, what=what: see([Obj(**(vars(k) | what)) for k in vehicles])
      self.assertFalse(braked(drive.go(**slow)))
    drive = Drive()
    drive.sm["modelV2"].laneLineProbs = [0.8, 0.2, 0.8, 0.8]
    self.assertFalse(braked(drive.go(**slow)))

  def test_starts_and_ends_softly_and_ends(self):
    out = Drive().go(faster=-25, across=1.0, seconds=6)
    first = next(i for i, a in enumerate(out) if a is not None)
    steps = np.diff([0.0, *braked(out[first:first + 20])])
    self.assertLessEqual(abs(steps).max(), ci.JERK * 0.05 + 1e-9)
    self.assertIsNone(out[-1])  # in our lane it is the lead's turn

  def test_off_other_car_and_errors(self):
    drive = Drive()
    drive.hint.params.get_bool.return_value = False
    self.assertFalse(braked(drive.go(across=1.0)))
    with mock.patch.object(ci, "Params"):
      self.assertFalse(ci.CutIn(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=False)).supported)  # without the ESCC
    drive = Drive()
    drive.sm = {}
    with mock.patch.object(ci.cloudlog, "exception"):
      self.assertFalse(braked(drive.go(across=1.0)))
    self.assertFalse(drive.hint.supported)


if __name__ == "__main__":
  unittest.main()
