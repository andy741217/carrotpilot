"""The steering test: what it sends, and everything that ends it"""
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
    self.angle, self.answers, self.follows, self.now = angle, answers, follows, 100.0
    self.asking, self.answer, self.torque, self.stock, self.fault, self.sent = 0, 1, 0, 3, False, []
    self.CS = Obj(canValid=True, standstill=True, vEgo=0.0, brakePressed=True, gasPressed=False, gearShifter=Gear.park, leftBlinker=False, rightBlinker=False)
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
      self.answer = 2 if self.asking > 3 and self.answers else 1
      for address, data, bus in out:
        assert (address, bus, len(data)) == (0x165, 0, 24)
        state, angle = data[11] >> 2, int.from_bytes(data[12:14], "little", signed=True) / 10
        self.sent.append((state, angle))
        if state == 5 and self.follows:
          self.angle += max(-1.0, min(1.0, angle - self.angle))
    return self.test.result


class TestParkSteer(unittest.TestCase):
  def test_nothing_without_being_asked(self):
    car = Car()
    self.assertIsNone(car.step(200))
    self.assertEqual(car.sent, [])

  def test_the_whole_test(self):
    car = Car()
    car.test.asked = True
    result = car.step(700)
    self.assertEqual(result["why"], "完成")
    self.assertAlmostEqual(result["most_left"], 25.0, delta=0.5)
    self.assertAlmostEqual(result["most_right"], -15.0, delta=0.5)
    self.assertAlmostEqual(car.angle, 5.0, delta=0.3)
    states = [s for s, _ in car.sent]
    self.assertEqual(states, sorted(states))  # first 4, then 5
    self.assertGreaterEqual(states.count(4), 6)
    angles = [a for s, a in car.sent]
    self.assertLess(max(abs(a - b) for a, b in zip(angles, angles[1:], strict=False)), 0.45)  # in 10 ms, the panda takes 1 in 20 ms
    count = len(car.sent)
    car.step(100)
    self.assertEqual(len(car.sent), count)

  def test_the_steering_does_not_want(self):
    car = Car(answers=False)
    car.test.asked = True
    self.assertEqual(car.step(200)["why"], "方向機沒有答應")
    self.assertEqual({s for s, _ in car.sent}, {4})

  def test_what_ends_it(self):
    cases = {"brake": lambda c: setattr(c.CS, "brakePressed", False), "moves": lambda c: setattr(c.CS, "standstill", False),
             "gas": lambda c: setattr(c.CS, "gasPressed", True), "engaged": lambda c: setattr(c.CC, "latActive", True),
             "gear": lambda c: setattr(c.CS, "gearShifter", Gear.reverse), "blinker": lambda c: setattr(c.CS, "leftBlinker", True),
             "can": lambda c: setattr(c.CS, "canValid", False), "stock": lambda c: setattr(c, "stock", 4), "fault": lambda c: setattr(c, "fault", True),
             "hands": lambda c: setattr(c, "torque", -400), "held": lambda c: setattr(c, "follows", False), "signal": lambda c: setattr(c, "signalling", True)}
    for name, change in cases.items():
      for before in (0, 60):
        car = Car()
        if before:
          car.test.asked = True
          car.step(before)
          self.assertIsNone(car.test.result)
        change(car)
        car.test.asked = not before
        car.step(100)
        self.assertNotIn(car.test.result["why"], ("完成", ""), name)
        count = len(car.sent)
        car.step(50)
        self.assertEqual(len(car.sent), count, name)  # and it stays off

  def test_not_with_the_wheel_far_turned(self):
    car = Car(angle=320.0)
    car.test.asked = True
    self.assertEqual(car.step()["why"], "方向盤先回正一點")


if __name__ == "__main__":
  unittest.main()
