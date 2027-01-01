"""The steering test: what it sends, and everything that ends it"""
import math
import unittest
from types import SimpleNamespace as Obj

from opendbc.car import structs
from openpilot.selfdrive.car import park_steer as module

Gear = structs.CarState.GearShifter


class Car:
  """A steering that answers after 30 ms and follows as far as it may"""
  def __init__(self, angle=5.0, answers=True, follows=True):
    self.test = module.ParkSteer.__new__(module.ParkSteer)
    original, module.supported = module.supported, lambda CP: True
    try:
      self.test.__init__(None)
    finally:
      module.supported = original
    self.lets_go, self.agreed = [], False
    self.top, self.springs, self.seen = 4.0, 0.0, []  # deg that the wheel turns in 10 ms, and goes back by when it is let go
    self.angle, self.answers, self.follows, self.now = angle, answers, follows, 100.0
    self.asking, self.answer, self.torque, self.stock, self.fault, self.sent = 0, 1, 0, 3, False, []
    self.CS = Obj(canValid=True, standstill=True, vEgo=0.0, brakePressed=True, gasPressed=False, gearShifter=Gear.drive, leftBlinker=False, rightBlinker=False)
    self.CC, self.signalling = Obj(enabled=False, latActive=False), False

  def step(self, frames=1):
    for _ in range(frames):
      self.now += 0.01
      wheel = bytes(3) + round(self.angle * 10).to_bytes(2, "little", signed=True) + bytes(11)
      steering = bytearray(24)
      steering[5], steering[6], steering[10:12] = self.answer << 1, 0x40 * self.fault, (self.torque + 4095).to_bytes(2, "little")
      stock = bytearray(24)
      stock[11] = self.stock << 2
      self.test.observe([(0, [(0x125, wheel, 0), (0xEA, bytes(steering), 0), (0x165, bytes(stock), 0)])], self.now)
      out = self.test.update(self.CS, self.CC, self.signalling, self.now)
      self.asking = self.asking + 1 if out else 0
      if out and out[0].dat[11] >> 2 == 4:
        self.agreed = self.answers
      elif not out or self.now in self.lets_go or any(self.now - 0.011 < t <= self.now for t in self.lets_go):
        self.agreed = False
      self.answer = 2 if self.agreed and (self.asking > 3 or self.answer == 2) else 1
      for address, data, bus in out:
        assert (address, bus, len(data)) == (0x165, 0, 24)
        state, angle = data[11] >> 2, int.from_bytes(data[12:14], "little", signed=True) / 10
        self.sent.append((state, angle))
        if state == 5 and self.follows:
          self.angle += max(-self.top, min(self.top, 0.1 * (angle - self.angle)))  # late by 0.1 s
      if not self.agreed:
        self.angle -= max(-self.springs, min(self.springs, self.angle))
      self.seen.append((self.agreed, self.angle))
    return self.test.result


class TestParkSteer(unittest.TestCase):
  def start(self, mode="small", frames=0, **kwargs):
    car = Car(**kwargs)
    car.test.asked = mode
    if frames:
      car.step(frames)
      self.assertIsNone(car.test.result)
    return car

  def check(self, car, rate):
    states, angles = [s for s, _ in car.sent], [a for s, a in car.sent if s == 5]
    self.assertEqual(states, sorted(states))  # first 4, then 5
    self.assertGreaterEqual(states.count(4), 6)
    self.assertLess(max(abs(a - b) for a, b in zip(angles, angles[2:], strict=False)), min(3.0, rate * 0.02 + 0.15))  # the panda's limit in 20 ms
    count = len(car.sent)
    car.step(100)
    self.assertEqual(len(car.sent), count)

  def test_nothing_without_being_asked(self):
    car = Car()
    self.assertIsNone(car.step(200))
    self.assertEqual(car.sent, [])

  def test_small(self):
    car = self.start()
    result = car.step(700)
    self.assertEqual(result["why"], "完成")
    self.assertAlmostEqual(result["most_left"], 25.0, delta=1.0)
    self.assertAlmostEqual(result["most_right"], -15.0, delta=1.0)
    self.assertAlmostEqual(car.angle, 5.0, delta=0.5)
    self.check(car, 20.0)

  def test_full(self):
    car = self.start("full")
    result = car.step(2000)
    self.assertEqual(result["why"], "完成")
    self.assertAlmostEqual(result["most_left"], 420.0, delta=2.0)
    self.assertAlmostEqual(result["most_right"], -420.0, delta=2.0)
    self.assertAlmostEqual(car.angle, 0.0, delta=2.0)
    self.assertLess(result["off"], 20.0)
    self.check(car, 120.0)

  def test_asks_again_when_the_steering_lets_go(self):
    car = self.start("full")
    car.lets_go = [102.0, 104.2, 111.0, 116.0]
    result = car.step(3000)
    self.assertEqual((result["why"], result["drops"]), ("完成", 4))
    self.assertAlmostEqual(result["most_right"], -420.0, delta=2.0)
    self.assertLess(result["off"], 20.0)
    states = [s for s, _ in car.sent]
    self.assertEqual(sum(a == 5 and b == 4 for a, b in zip(states, states[1:], strict=False)), 4)  # and every time it asks first
    for a, b in zip(car.sent, car.sent[1:], strict=False):
      self.assertLess(abs(a[1] - b[1]), 2.0 if a[0] <= b[0] else 15.0)  # from where the wheel is
    car = self.start("full")
    car.lets_go = [101.0 + 0.5 * i for i in range(7)]
    self.assertIn("C4 底層擋住了", car.step(2500)["why"])  # too often. The echo of the panda is missing here
    car = self.start("full", 100)
    car.answers = False
    car.lets_go = [car.now + 0.5]
    self.assertEqual(car.step(300)["why"], "方向機沒有答應")

  def test_a_heavy_wheel_is_waited_for(self):
    """On a standing tyre it turned slower than asked, was 40 degrees behind, and the panda stopped it, six times"""
    for top in (0.2, 0.35, 0.6):
      car = Car(angle=0.0)
      car.top = top
      self.park(car, -400.0, 2500)
      self.assertIsNone(car.test.result)
      self.assertAlmostEqual(car.angle, -400.0, delta=2.0)
      self.assertLessEqual(max(abs(a - w) for (s, a), (_, w) in zip(car.sent, car.seen[-len(car.sent):], strict=True) if s == 5), 26.0)
    car = Car(angle=0.0)
    car.top = 0.005
    self.park(car, -400.0, 400)
    self.assertIn("轉不動", car.test.result["why"])

  def test_takes_hold_again_only_of_a_wheel_at_rest(self):
    car = Car(angle=0.0)
    car.springs = 1.2
    self.park(car, 300.0, 500)
    car.lets_go = [car.now + 0.2]
    count = len(car.seen)
    self.park(car, 300.0, 1000)
    self.assertIsNone(car.test.result)
    self.assertAlmostEqual(car.angle, 300.0, delta=2.0)
    held = [h for h, _ in car.seen[count:]]
    again = count + held.index(True, held.index(False))
    self.assertLess(abs(car.seen[again - 1][1] - car.seen[again - 4][1]), 0.5)

  def test_slower_when_the_steering_works_hard(self):
    way = []
    for torque in (0, 300, -340):
      car = Car(angle=0.0)
      self.park(car, 300.0, 50)
      car.torque = torque
      self.park(car, 300.0, 100)
      way.append(car.angle)
    self.assertGreater(way[0], way[1] + 10)
    self.assertGreater(way[1], way[2] + 5)
    self.assertGreater(way[2], 15)

  def test_roll(self):
    car = self.start("roll", 500)
    self.assertAlmostEqual(car.angle, 200.0, delta=1.0)
    car.CS.brakePressed, car.CS.standstill, car.CS.vEgo = False, False, 1.0
    result = car.step(900)
    self.assertEqual(result["why"], "完成")
    self.assertAlmostEqual(car.angle, 0.0, delta=2.0)
    self.assertGreaterEqual(result["way"], 4.0)
    self.check(car, 90.0)
    car = self.start("roll", 500)
    car.CS.vEgo = 1.5
    self.assertIn("太快", car.step(2)["why"])
    car = self.start("roll", 500)
    self.assertIn("沒有走", car.step(7000)["why"])
    for standing, brake in ((False, True), (True, False)):  # it starts standing
      car = self.start("roll")
      car.CS.standstill, car.CS.brakePressed = standing, brake
      self.assertNotEqual(car.step(5)["why"], "完成")
      self.assertEqual(car.sent, [])

  def test_the_steering_does_not_want(self):
    car = self.start(answers=False)
    self.assertEqual(car.step(200)["why"], "方向機沒有答應")
    self.assertEqual({s for s, _ in car.sent}, {4})

  def test_what_ends_it(self):
    always = {"engaged": lambda c: setattr(c.CC, "latActive", True), "gear": lambda c: setattr(c.CS, "gearShifter", Gear.park),
              "blinker": lambda c: setattr(c.CS, "leftBlinker", True), "can": lambda c: setattr(c.CS, "canValid", False),
              "stock": lambda c: setattr(c, "stock", 4), "fault": lambda c: setattr(c, "fault", True), "hands": lambda c: setattr(c, "torque", -400),
              "held": lambda c: setattr(c, "follows", False), "signal": lambda c: setattr(c, "signalling", True)}
    standing = {"brake": lambda c: setattr(c.CS, "brakePressed", False), "moves": lambda c: setattr(c.CS, "standstill", False),
                "gas": lambda c: setattr(c.CS, "gasPressed", True)}
    for mode in module.MODES:
      for name, change in (always | (standing if mode != "roll" else {})).items():
        for before in (0, 60):
          car = self.start(mode, before)
          change(car)
          car.step(400)
          self.assertIsNotNone(car.test.result, (mode, name))
          self.assertNotIn(car.test.result["why"], ("完成", ""), (mode, name))
          count = len(car.sent)
          car.step(50)
          self.assertEqual(len(car.sent), count, name)  # and it stays off

  def park(self, car, angle, frames, session=7):
    for i in range(frames):
      if i % 10 == 0:
        car.test.follow(session, angle, car.now)
      car.step()

  def test_follows_the_phone(self):
    car = Car(angle=380.0)  # a parking goes on with the wheel far turned
    car.CS.brakePressed, car.CS.leftBlinker = False, True
    self.park(car, -430.0, 2100)  # slowly, the tyre stands
    self.assertIsNone(car.test.result)
    self.assertAlmostEqual(car.angle, -430.0, delta=2.0)
    car.CS.vEgo, car.CS.standstill = 0.6, False
    self.park(car, -100.0, 600)
    self.assertAlmostEqual(car.angle, -100.0, delta=2.0)
    count = len(car.sent)
    self.park(car, None, 100)  # it has enough
    self.assertEqual(len(car.sent), count)
    car.CS.gearShifter = Gear.neutral  # on the way from D to R
    self.park(car, 50.0, 100)
    self.assertEqual(len(car.sent), count)
    car.CS.gearShifter = Gear.reverse
    self.park(car, 50.0, 500)
    self.assertIsNone(car.test.result)
    self.assertAlmostEqual(car.angle, 50.0, delta=2.0)
    self.assertEqual(car.sent[count][0], 4)
    car.step(100)  # mapweb is gone
    count = len(car.sent)
    car.step(100)
    self.assertEqual(len(car.sent), count)

  def test_the_log_has_the_torque(self):
    car = Car()
    self.park(car, 300.0, 200)
    car.torque = 900
    self.park(car, 300.0, 5)
    car.torque = 0
    self.park(car, 300.0, 50)
    self.assertEqual([p[1] for p in car.test.seen["pulses"]], [900])
    self.assertAlmostEqual(car.test.seen["pulses"][0][0], 50, delta=15)

  def test_slower_on_a_standing_tyre(self):
    far = []
    for speed in (0.0, 0.6):
      car = Car()
      car.CS.vEgo, car.CS.standstill = speed, speed == 0.0
      self.park(car, 400.0, 400)
      far.append(car.angle)
    self.assertLess(far[0], 0.65 * far[1])

  def test_what_ends_a_parking(self):
    for name, change in {"engaged": lambda c: setattr(c.CC, "enabled", True), "fast": lambda c: setattr(c.CS, "vEgo", 1.5),
                         "hands": lambda c: setattr(c, "torque", -400), "stock": lambda c: setattr(c, "stock", 4),
                         "fault": lambda c: setattr(c, "fault", True), "held": lambda c: setattr(c, "follows", False)}.items():
      car = Car()
      self.park(car, 300.0, 100)
      change(car)
      self.park(car, 300.0, 200)
      self.assertEqual(car.test.result["mode"], "park", name)
      count = len(car.sent)
      car.CC.enabled, car.CS.vEgo, car.torque, car.stock, car.fault, car.follows = False, 0.0, 0, 3, False, True
      self.park(car, 300.0, 200)
      self.assertEqual(len(car.sent), count, name)  # not again by itself
      self.park(car, 300.0, 50, session=8)
      self.assertGreater(len(car.sent), count, name)

  def test_never_a_wild_angle(self):
    for angle in (9000.0, math.inf, math.nan):
      car = Car(angle=400.0)
      self.park(car, angle, 300)
      self.assertLessEqual(max((abs(a) for _, a in car.sent), default=0.0), 430.0)

  def test_not_with_the_wheel_far_turned(self):
    self.assertEqual(self.start(angle=320.0).step()["why"], "方向盤先回正一點")


if __name__ == "__main__":
  unittest.main()
