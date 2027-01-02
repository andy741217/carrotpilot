"""What comes across in front of us: when it warns, when it brakes, and that it lets everything else alone"""
import math
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

from opendbc.car.structs import car
from openpilot.sunnypilot.selfdrive.controls.lib import cross_traffic as ct

KPH = 1 / 3.6
LEFT, RIGHT = ct.EventName.crossTrafficLeft, ct.EventName.crossTrafficRight


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4, trust=10):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure, trust=trust)


class Junction:
  """others: [m ahead, m to the left, km/h, the way it goes in degrees: 90 to the left, -90 to the right]"""
  def __init__(self, *others, speed=15, mode=ct.BRAKE, driving=True, gas=False, drives=True):
    self.params = Obj(get=lambda *a, **k: mode)
    with mock.patch.object(ct, "Params", lambda: self.params):
      self.cross = ct.CrossTraffic(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    self.cross.receive = self.receive
    self.CS = Obj(vEgo=speed * KPH, steeringAngleDeg=0.0, gasPressed=gas, gearShifter=car.CarState.GearShifter.drive)
    self.others, self.t, self.a, self.events = [list(o) for o in others], 100.0, 0.0, set()
    self.cycles = 0
    self.driving, self.drives, self.extra, self.hardest, self.way, self.gap, self.out = driving, drives, {}, 0.0, 0.0, math.inf, None

  def receive(self):
    self.cycles += 1
    sure = self.cycles > 2
    self.cross.around.take(Obj(front=True, corner=True, vehicles=[
      vehicle(x - 2.1, y, speed * KPH * math.cos(math.radians(way)), speed * KPH * math.sin(math.radians(way)), number=i, **({"sure": sure} | self.extra))
      for i, (x, y, speed, way) in enumerate(self.others)]), self.t)

  def go(self, seconds):
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      for o in self.others:
        o[0] += (o[2] * KPH * math.cos(math.radians(o[3])) - self.CS.vEgo) * 0.05
        o[1] += o[2] * KPH * math.sin(math.radians(o[3])) * 0.05
        if abs(o[1]) < 0.95 + 2.2 and -4.68 - 1.0 < o[0] - 0.0 < 1.0:
          self.gap = 0.0  # touched
      events = Obj(add=self.events.add)
      self.out = self.cross.update({"carState": self.CS}, events, self.driving, self.a, self.t)
      want = self.out[0] if self.out is not None else 0.0
      self.hardest = min(self.hardest, want)
      self.a += max(min(want - self.a, 0.5), -0.5)  # the brakes need a moment
      if self.drives:
        self.CS.vEgo = max(self.CS.vEgo + self.a * 0.05, 0.0)
    return self


class TestCrossTraffic(unittest.TestCase):
  def test_warns_and_stops_before_its_way(self):
    for speed, other, side in ((15, (9, 14, 25, -90), LEFT), (15, (9, -14, 25, 90), RIGHT), (20, (12, 16, 30, -90), LEFT), (10, (6, 15, 35, -90), LEFT)):
      with self.subTest(speed=speed, other=other):
        j = Junction(other, speed=speed).go(4)
        self.assertEqual(j.events, {side})
        self.assertLess(j.hardest, -0.9)
        self.assertGreaterEqual(j.hardest, -ct.MOST)
        self.assertGreater(j.gap, 0.0)
        self.assertIsNone(j.out)  # and lets go when it has passed

  def test_an_echo(self):
    """2027-01-02, 34 km/h in town: at 35 km/h out of a closed house, and nobody came. The radar was sure of it to 1 of 10"""
    for more, want in (({"trust": 1}, set()), ({"trust": 4, "sources": 2}, set()), ({"trust": 4, "sources": 3}, {LEFT}), ({"trust": 6}, {LEFT})):
      j = Junction((9, 14, 25, -90))
      j.extra = more
      self.assertEqual(j.go(1.5).events, want)
    j = Junction((9, 6, 10, -90), speed=15)  # waits at the corner, and seems to move
    j.extra = {"trust": 4, "sources": 3}
    self.assertEqual((j.go(2).events, j.hardest), (set(), 0.0))

  def test_brakes_only_for_what_the_radar_is_sure_of(self):
    """2027-01-02, 36 km/h and a green light: 2.4 m/s^2 for an echo of 3 of 10 that the camera seemed to see too"""
    for speed in (15, 0.0):
      j = Junction((9 if speed else 4, 14, 25, -90), speed=speed)
      j.extra = {"trust": 4, "sources": 3}
      outs = []
      for _ in range(30):
        outs.append(j.go(0.05).out)
      self.assertEqual((set(outs), j.hardest), ({None}, 0.0))
      self.assertEqual(j.events, {LEFT} if speed else set())

  def test_no_faster_toward_him(self):
    """He can still be stopped for without the brakes, or not any more: then at least we don't get faster"""
    for other, speed in (((14, 12, 18, -90), 15), ((3, 9, 25, -90), 25)):
      j = Junction(other, speed=speed, drives=False)
      j.a = 2.0
      got = [j.go(0.05).out for _ in range(12)]
      most = [o[0] for o in got if o is not None]
      self.assertTrue(most and all(-0.01 < m <= 2.0 for m in most[:6]), (other, got))
      self.assertLess(min(most), 0.1)

  def test_without_it_we_would_meet(self):
    self.assertEqual(Junction((9, 14, 25, -90), speed=15, mode=ct.WARN).go(4).gap, 0.0)

  def test_only_warns(self):
    for change in ({"mode": ct.WARN}, {"driving": False}, {"gas": True}):
      j = Junction((9, 14, 25, -90), **change).go(1.5)
      self.assertEqual((j.events, j.hardest), ({LEFT}, 0.0))

  def test_off(self):
    j = Junction((9, 14, 25, -90), mode=ct.OFF).go(3)
    self.assertEqual((j.events, j.hardest), (set(), 0.0))

  def test_too_late_to_stop_before_it(self):
    j = Junction((3.0, 9, 30, -90), speed=25).go(0.5)
    self.assertEqual((j.events, j.hardest), ({LEFT}, 0.0))

  def test_goes_on_braking_when_it_gets_tight(self):
    j = Junction((9.0, 14, 25, -90), speed=20)
    j.go(0.3)
    self.assertLess(j.hardest, 0.0)
    j.others[0][0] -= 1.5  # nearer than it looked
    j.go(0.1)
    self.assertLess(j.out[0], -2.0)

  def test_what_does_not_count(self):
    for name, speed, other in (("goes away", 15, (9, 5, 25, 90)), ("long gone before us", 15, (25, 8, 40, -90)), ("long after us", 30, (3, 30, 15, -90)),
                               ("far ahead while we stand", 0, (20, 15, 40, -90)), ("towards us", 15, (20, 3.4, 30, 180)), ("our way", 15, (10, 0, 15, 0)),
                               ("walks or stands", 15, (9, 5, 4, -90)), ("behind us", 15, (-8, 10, 30, -90)), ("we are too fast", 60, (15, 15, 30, -90))):
      with self.subTest(name):
        j = Junction(other, speed=speed).go(3)
        self.assertEqual((j.events, j.hardest), (set(), 0.0))

  def test_the_other_lanes_of_the_road_we_turn_into(self):
    def brakes(x, y, ahead, left, bend):
      return ct.danger(ct.Mover(vehicle(x - 2.1, y, ahead, left)), 22 * KPH, bend)[2]

    self.assertFalse(brakes(19, 25, -1.0, -5.4, 0.052))  # 2027-01-02 14:11, left turn on a green arrow
    self.assertFalse(brakes(19, -25, -1.0, 5.4, -0.052))
    self.assertTrue(brakes(19, 18, -1.0, -5.4, 0.02))  # hardly a bend: it does cross
    self.assertTrue(brakes(9, 12, 0.0, -5.4, 0.052))  # we are there before we have turned

  def test_one_that_slows_down_on_its_way(self):
    j = Junction((7, 9, 14, -90), speed=13, drives=False).go(0.5)
    j.others[0][2] = 5  # 2027-01-02 18:22: from 14 to 4 km/h, and on again right before us
    j.go(0.2)
    self.assertLess(j.out[0], -0.5)
    self.assertEqual(Junction((7, 6, 5, -90), speed=13).go(0.7).hardest, 0.0)  # was never faster: someone on foot, or noise

  def test_says_for_whom_it_brakes(self):
    j = Junction((9, 14, 25, -90)).go(0.5)
    self.assertIn("25 km/h, trust 10", j.cross.why)
    self.assertEqual(Junction((9, 14, 25, 90)).go(0.5).cross.why, "")

  def test_while_we_stand(self):
    j = Junction((3, 18, 30, -90), speed=0).go(1.0)
    self.assertEqual((j.events, j.out[1]), (set(), True))  # waits without a sound
    self.assertIsNone(j.go(4).out)
    self.assertEqual(Junction((3, 18, 30, -90), speed=0, driving=False).go(1.0).events, set())
    self.assertEqual(Junction((3, 18, 30, -90), speed=0, driving=False, gas=True).go(1.0).events, {LEFT})

  def test_one_report_or_only_guesses(self):
    self.assertEqual(Junction((9, 14, 25, -90)).go(0.1).events, set())
    for extra in ({"sure": False}, {"sources": 0}):
      j = Junction((9, 14, 25, -90))
      j.extra = extra
      self.assertEqual(j.go(2).events, set())

  def test_other_gears_cars_and_errors(self):
    j = Junction((9, 14, 25, -90))
    j.CS.gearShifter = car.CarState.GearShifter.reverse
    self.assertEqual(j.go(2).events, set())
    with mock.patch.object(ct, "Params", lambda: None):
      self.assertFalse(ct.CrossTraffic(Obj(carFingerprint="HYUNDAI_IONIQ_5", openpilotLongitudinalControl=True)).supported)
    j = Junction((9, 14, 25, -90))
    j.cross.receive = mock.Mock(side_effect=ValueError)
    with mock.patch.object(ct.cloudlog, "exception"):
      self.assertIsNone(j.go(1).out)
    self.assertFalse(j.cross.supported)


if __name__ == "__main__":
  unittest.main()
