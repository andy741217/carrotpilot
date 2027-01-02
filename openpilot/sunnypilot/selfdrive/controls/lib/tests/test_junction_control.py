"""From the message of navd to the brakes: what each setting may do at a junction of the route, and that off means off"""
import math
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

from opendbc.car.structs import car
from openpilot.selfdrive.navigation import route_junctions as rj
from openpilot.sunnypilot.selfdrive.controls.lib import junction_control as jc, t_junction as rule

D = car.CarState.GearShifter.drive
STEM = rj.RouteJunction(0.0, 4.2, rj.STEM, "", rj.RIGHT, False, 2, 2)


class Sm(dict):
  def __init__(self, **more):
    super().__init__(**more)
    self.seen = self.alive = self.valid = dict.fromkeys(("navInstruction",), True)
    self.logMonoTime = {"navInstruction": 0, "trafficLight": 0}


class Drive:
  """We come from 90 m before the junction. others: [m from our road, positive to the left, km/h], all on the near lane unless a fourth number, the m
  beyond the edge, says else. error: m that the map has the junction too far. The list of the radars shows who is nearer than see m"""
  def __init__(self, mode, *others, junction=STEM, speed=40, assist="slow", see=28.0, error=0.0, left=90.0, engaged=True, still=()):
    self.params = Obj(get=lambda *a, **k: self.mode)
    self.mode = mode
    with mock.patch.object(jc, "Params", lambda: self.params):
      self.control = jc.JunctionControl(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    self.control.around.receive = self.receive
    self.junction, self.assist, self.see, self.error, self.left, self.still = junction, assist, see, error, left, still
    self.others = [[*o, 2.0] if len(o) == 2 else list(o) for o in others]
    self.CS = Obj(vEgo=speed / 3.6, steeringAngleDeg=0.0, gasPressed=False, brakePressed=False, gearShifter=D, leftBlinker=False, rightBlinker=False)
    self.sm = Sm(carState=self.CS, carControl=Obj(longActive=engaged), radarState=Obj(leadOne=Obj(present=False, dRel=0.0)))
    self.t, self.a, self.limit, self.events, self.touched, self.hardest, self.states = 100.0, 0.0, speed / 3.6, set(), False, 0.0, []
    self.route, self.slowest = True, math.inf
    self.light = None  # (state, m behind the junction): what the camera sees

  def navd(self):
    maneuvers = [Obj(distance=0.0, type=self.assist, modifier="90")] if self.assist else []
    if self.junction is not None:
      e = rj.entry(self.junction._replace(at=self.left + self.error + jc.BUMPER), 0.0)
      maneuvers.append(Obj(**e))
    self.sm["navInstruction"] = Obj(maneuverDistance=self.left, maneuverType="end of road", maneuverModifier="right", allManeuvers=maneuvers)
    self.sm.logMonoTime["navInstruction"] = self.t * 1e9
    self.sm.valid["navInstruction"] = self.route

  def receive(self):
    edge = self.left - self.junction.before
    out = [Obj(number=i, x=edge + beyond, y=y, ahead=0.0, left=-math.copysign(speed / 3.6, toward), length=4.4, trust=10, sources=2, sure=True)
           for i, (y, speed, beyond, toward) in enumerate(self.around()) if abs(y) < self.see]
    self.control.around.take(Obj(front=True, corner=True, vehicles=out, still=self.still), self.t)

  def around(self):
    return [(y, speed, beyond, start) for (y, speed, beyond), start in zip(self.others, self.starts, strict=True)]

  def go(self, seconds):
    self.starts = getattr(self, "starts", [o[0] for o in self.others])
    for i in range(round(seconds * 20)):
      if i % 20 == 0:
        self.navd()
      self.t += 0.05
      if self.light is not None:
        self.sm["trafficLight"] = Obj(state=self.light[0], since=5.0, distance=self.left + self.light[1])
        self.sm.logMonoTime["trafficLight"] = self.t * 1e9
      events = Obj(add=self.events.add)
      speed = self.control.update(self.sm, events, self.a, self.t)
      want = min(max((min(self.limit, speed if speed is not None else math.inf) - self.CS.vEgo) * 1.0, -1.0), 0.8)
      stand = False
      if self.control.most is not None:
        want, stand = min(want, self.control.most[0]), self.control.most[1]
      if self.control.answer is not None:
        self.states.append(self.control.answer.state)
      self.hardest = min(self.hardest, want)
      self.a += max(min(want - self.a, 0.3), -0.3)
      v = self.CS.vEgo = 0.0 if stand and self.CS.vEgo < 0.3 else max(self.CS.vEgo + self.a * 0.05, 0.0)
      self.left, self.slowest = self.left - v * 0.05, min(self.slowest, v)
      for o, start in zip(self.others, self.starts, strict=True):
        o[0] -= math.copysign(o[1] / 3.6, start) * 0.05
        ahead = self.left - self.junction.before + o[2]
        self.touched |= -4.68 - 0.95 < ahead < 0.95 and abs(o[0]) < 0.95 + 2.2
    return self


class TestModes(unittest.TestCase):
  def test_off(self):
    d = Drive(jc.OFF, [25, 40]).go(8)
    self.assertEqual((d.states, d.events, d.control.most), ([], set(), None))
    self.assertAlmostEqual(d.CS.vEgo * 3.6, 40, delta=0.1)

  def test_show_only(self):
    d = Drive(jc.SHOW_IT, [75, 35]).go(6.5)
    self.assertAlmostEqual(d.CS.vEgo * 3.6, 40, delta=0.1)
    self.assertEqual(d.events, set())
    self.assertIn(rule.YIELD, d.states)

  def test_slow_down(self):
    d = Drive(jc.SLOW_DOWN).go(9.5)
    self.assertLess(d.left, 12)
    self.assertLess(d.CS.vEgo * 3.6, 18)
    self.assertGreaterEqual(d.CS.vEgo * 3.6, 14)
    self.assertGreaterEqual(d.hardest, -1.0)

  def test_waits_for_him(self):
    """He is there when we are: we stand before his way, and stay until the accelerator"""
    d = Drive(jc.WAIT, [100, 35]).go(15)
    self.assertFalse(d.touched)
    self.assertEqual(d.CS.vEgo, 0.0)
    self.assertGreater(d.left - d.junction.before, -0.5)
    self.assertGreaterEqual(d.hardest, -rule.TOO_MUCH)
    self.assertEqual(len(d.events), 1)
    d.go(20)
    self.assertEqual((d.CS.vEgo, d.control.answer.state), (0.0, rule.HOLD))  # he has long gone
    d.CS.gasPressed = True
    d.go(0.5)
    self.assertIsNone(d.control.most)
    d.CS.gasPressed = False
    d.go(3)
    self.assertEqual(d.control.answer.state if d.control.answer else rule.GO, rule.GO)
    self.assertGreater(d.CS.vEgo, 1.0)

  def test_he_passes_while_we_roll(self):
    """It doesn't go on by itself after it braked for somebody at the edge, also when we never came to a stop for him"""
    for away, speed in ((90, 35), (105, 35), (120, 50), (135, 50)):
      d = Drive(jc.WAIT, [away, speed]).go(25)
      self.assertEqual((d.CS.vEgo, d.touched, d.control.answer.state), (0.0, False, rule.HOLD), (away, speed))

  def test_nobody_seen(self):
    """It gets slower, and doesn't stop out of nothing"""
    d = Drive(jc.WAIT).go(14)
    self.assertLess(d.left, 0.0)
    self.assertIsNone(d.control.most)

  def test_what_lets_it_alone(self):
    for more in ({"assist": ""}, {"engaged": False}, {"junction": STEM._replace(light=True)}):
      d = Drive(jc.WAIT, [100, 35], **more).go(8)
      self.assertAlmostEqual(d.CS.vEgo * 3.6, 40, delta=0.1, msg=more)
      self.assertEqual(d.events, set())

  def test_the_pedals(self):
    d = Drive(jc.WAIT, [100, 35]).go(8.5)
    self.assertIsNotNone(d.control.most)
    d.CS.gasPressed = True
    d.go(0.1)
    self.assertIsNone(d.control.most)

  def test_route_lost_while_waiting(self):
    d = Drive(jc.WAIT, [100, 35]).go(15)
    d.route = False
    d.go(4)
    self.assertEqual((d.CS.vEgo, d.control.most[1]), (0.0, True))
    d.sm["carControl"].longActive = False  # taken over: nothing is left of it
    d.go(0.2)
    d.sm["carControl"].longActive = True
    d.go(0.2)
    self.assertIsNone(d.control.most)

  def test_past_side_roads(self):
    """No slower where our road just goes on. 30 km/h there braked at every lane of a country road, 2027-01-02. Only for a bigger road"""
    plain = rj.RouteJunction(0.0, 2.6, rj.THROUGH, rj.LEFT, rj.ON, False, 2, 1)
    for mode in (jc.SLOW_DOWN, jc.WAIT):
      self.assertAlmostEqual(Drive(mode, junction=plain, speed=60).go(8).slowest * 3.6, 60, delta=0.2)
    big = plain._replace(other_lanes=4)
    self.assertLess(Drive(jc.WAIT, junction=big, speed=50).go(12).slowest * 3.6, 20)

  def test_an_error_ends_it(self):
    d = Drive(jc.WAIT)
    d.navd()
    with mock.patch.object(d.control, "decide", side_effect=RuntimeError):
      self.assertIsNone(d.control.update(d.sm, None, 0.0, 101.0))
    self.assertIsNone(d.control.update(d.sm, None, 0.0, 101.05))

  def test_other_cars(self):
    with mock.patch.object(jc, "Params", lambda: None):
      c = jc.JunctionControl(Obj(carFingerprint="HYUNDAI_IONIQ_5", openpilotLongitudinalControl=True))
    self.assertIsNone(c.update({}, None, 0.0, 1.0))

  def test_message(self):
    d = Drive(jc.WAIT, [100, 35]).go(9)
    out = Obj()
    d.control.fill(out)
    self.assertTrue(out.on and out.acts)
    self.assertEqual((out.role, out.way), ("stem", "right"))
    self.assertGreater(out.need, 6.0)


class TestTraffic(unittest.TestCase):
  def test_every_moment(self):
    """Who can be stopped for in time is, or it says that it is too late"""
    for error in (-5.0, 0.0, 5.0):
      for speed in (20, 35, 50):
        for away in range(20, 170, 6):
          d = Drive(jc.WAIT, [away, speed], error=error).go(14)
          if d.touched:
            self.assertIn(rule.LATE, d.states, (error, speed, away))

  def test_light_that_the_map_does_not_have(self):
    for light, slows in ((None, True), (("green", 20), False), (("red", 20), False), (("green", 150), True), (("", 20), True)):
      with self.subTest(light=light):
        d = Drive(jc.WAIT)
        d.light = light
        d.go(8)
        self.assertEqual(d.hardest < -0.5, slows)

  def test_light_seen_while_we_wait_does_not_let_us_go(self):
    d = Drive(jc.WAIT, (40, 20), (70, 20), (100, 20)).go(14)
    self.assertTrue(d.control.holding)
    d.light = ("green", 20)
    d.go(3)
    self.assertTrue(d.control.holding)


if __name__ == "__main__":
  unittest.main()
