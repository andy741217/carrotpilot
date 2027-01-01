"""The rear guard: when a car from behind holds a lane change back, and that nothing else changes."""
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib import desire_helper as dh
from openpilot.sunnypilot.selfdrive.controls.lib import rear_guard as rg

KPH = 1 / 3.6
STATE = log.LaneChangeState


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure)


def point(gap, y, faster=0.0, ours=110, **more):
  """gap: m between the two cars"""
  return vehicle(-gap - rg.CARS, y, (ours + faster) * KPH, **more)


def close(*vehicles, speed=110, steer=0.0):
  return rg.too_close(vehicles, speed * KPH, steer)


class TestDistance(unittest.TestCase):
  def test_regulation(self):
    for v, faster, m in ((110, 0, 31), (110, 20, 43), (110, 40, 67), (110, 60, 100), (90, 20, 38), (90, -30, 13), (60, -40, 8)):
      self.assertAlmostEqual(rg.needed(faster * KPH, v * KPH), m, delta=0.8)

  def test_both_sides(self):
    for y, want in ((3.5, (True, False)), (-3.5, (False, True)), (0.0, (False, False)), (7.5, (False, False)), (-7.5, (False, False))):
      self.assertEqual(close(point(20, y)), want)

  def test_speed_and_distance(self):
    for gap, faster, want in ((25, 0, True), (35, 0, False), (60, 40, True), (75, 40, False), (90, 60, True), (20, -30, False), (6, -30, True)):
      with self.subTest(gap=gap, faster=faster):
        self.assertEqual(close(point(gap, 3.5, faster))[0], want)

  def test_what_is_no_car_in_that_lane(self):
    for p in (point(10, 3.5, -110), point(10, 3.5, -200), point(10, 3.5, sure=False), point(-30, 3.5)):  # stands, oncoming, a glimpse, ahead
      self.assertEqual(close(p), (False, False))

  def test_one_that_speeds_up(self):
    self.assertEqual(close(point(42, 3.5, 10)), (False, False))
    self.assertEqual(close(point(42, 3.5, 10, accel=2.5)), (True, False))

  def test_bends(self):
    self.assertEqual(close(point(70, 3.5, 60), steer=8.0), (False, False))  # far away in a sharp bend it is not known
    self.assertEqual(close(point(15, 3.5), steer=8.0), (True, False))


class TestGuard(unittest.TestCase):
  def setUp(self):
    with mock.patch.object(rg, "Params"):
      self.guard = rg.RearGuard(Obj(carFingerprint="KIA_EV6"))
    self.guard.params.get_bool.return_value = True
    self.CS = Obj(vEgo=110 * KPH, steeringAngleDeg=0.0, leftBlinker=True, rightBlinker=False)
    self.points, self.radar, self.t = [], True, 100.0
    self.guard.receive = self.receive

  def receive(self):
    if self.radar:
      self.guard.around.take(Obj(vehicles=self.points, front=True, corner=True), self.t)

  def go(self, seconds):
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      self.guard.update(self.CS, self.t)
    return self.guard.left, self.guard.right

  def test_comes_and_goes(self):
    self.points = [point(20, 3.5)]
    self.assertEqual(self.go(0.05), (False, False))  # one glimpse is not enough
    self.assertEqual(self.go(0.15), (True, False))
    self.points = []
    self.assertEqual(self.go(0.5), (True, False))    # the radars lose a car for a moment
    self.assertEqual(self.go(0.5), (False, False))

  def test_switched_off_no_blinker_no_radar_other_car(self):
    self.points = [point(20, 3.5)]
    self.CS.leftBlinker = False
    self.assertEqual(self.go(1), (False, False))
    self.CS.leftBlinker = True
    self.assertEqual(self.go(1), (True, False))
    self.radar = False
    self.assertEqual(self.go(2), (False, False))
    self.radar = True
    self.guard.params.get_bool.return_value = False
    self.assertEqual(self.go(5), (False, False))
    with mock.patch.object(rg, "Params"):
      self.assertFalse(rg.RearGuard(Obj(carFingerprint="HYUNDAI_IONIQ_5")).supported)

  def test_an_error_does_not_stop_the_model(self):
    self.points = [None]
    with mock.patch.object(rg.cloudlog, "exception"):
      self.assertEqual(self.go(1), (False, False))
    self.assertFalse(self.guard.supported)


class TestLaneChange(unittest.TestCase):
  def setUp(self):
    self.DH = dh.DesireHelper()
    for x in (self.DH.alc, self.DH.lane_turn_controller):
      x.update_params = lambda: None
    self.DH.alc.lane_change_set_timer, self.DH.alc.lane_change_bsm_delay = 2, False  # changes lanes without a nudge
    self.CS = Obj(vEgo=30.0, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False, steeringPressed=False,
                  steeringTorque=0.0, brakePressed=False)

  def go(self, seconds, rear=(False, False), prob=1.0):
    for _ in range(round(seconds * 20)):
      self.DH.update(self.CS, True, prob, left_rear=rear[0], right_rear=rear[1])
    return self.DH.lane_change_state, self.DH.desire

  def test_waits_until_the_car_has_passed(self):
    self.go(0.1)
    self.CS.leftBlinker = True
    self.assertEqual(self.go(5, (True, False)), (STATE.preLaneChange, log.Desire.none))
    self.CS.steeringPressed, self.CS.steeringTorque = True, 300.0  # a nudge does not start it either
    self.assertEqual(self.go(1, (True, False))[0], STATE.preLaneChange)
    self.CS.steeringPressed = False
    self.assertEqual(self.go(1), (STATE.laneChangeStarting, log.Desire.laneChangeLeft))

  def test_the_other_side_does_not_matter(self):
    self.go(0.1)
    self.CS.leftBlinker = True
    self.assertEqual(self.go(3, (False, True))[0], STATE.laneChangeStarting)

  def test_never_stops_one_that_has_started(self):
    self.go(0.1)
    self.CS.rightBlinker = True
    self.assertEqual(self.go(3), (STATE.laneChangeStarting, log.Desire.laneChangeRight))
    self.assertEqual(self.go(1, (True, True)), (STATE.laneChangeStarting, log.Desire.laneChangeRight))


if __name__ == "__main__":
  unittest.main()
