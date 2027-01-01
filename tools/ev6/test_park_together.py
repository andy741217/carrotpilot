"""The guide of a parking (system/mapweb/park_guide.py) and the steering (selfdrive/car/park_steer.py) together, as they run in the car"""
import math
import os
import tempfile
import unittest
from unittest import mock

from openpilot.system.mapweb.park_guide import ParkGuide, move
from tools.ev6 import test_park_guide, test_park_steer

Gear, steer = test_park_steer.Gear, test_park_steer.module


class Together(test_park_guide.Drive):
  """effort: torque at the wheel while it turns. The more, the slower it turns. The steering never lets go here"""
  def __init__(self, seed, side, effort, speed):
    self.car, self.effort, self.shift = test_park_steer.Car(angle=0.0), effort, 0.0
    super().__init__(seed, side=side)
    self.usual = speed

  def step(self):
    self.now += 0.05
    self.shift -= 0.05
    way = self.speed * 0.05 * (-1 if self.gear == "R" else 1)
    before, self.real = self.real, move(self.real, self.wheel, way)
    self.here.move(self.now, way / 0.05 * self.scale, self.wheel, (self.real[2] - before[2]) / 0.05 * self.turned + self.bias)
    self.guide.heard = self.now
    gear = self.gear if self.shift <= 0 else ""  # by way of neutral
    shown, order = self.guide.update(self.now, self.here, gear, self.wheel, self.speed, True)
    car = self.car
    car.CS.gearShifter = {"D": Gear.drive, "R": Gear.reverse, "": Gear.neutral}[gear]
    car.CS.vEgo, car.CS.standstill = self.speed, self.speed == 0
    for _ in range(5):
      if order is not None:
        car.test.follow(order["session"], order["angle"] if order["steer"] else None, car.now + 0.01)
      angle = car.angle
      car.step()
      car.torque = int(self.effort * max(-1.0, min(1.0, (car.angle - angle) / 0.6)))
    car.test.files()
    self.wheel = car.angle
    if shown["say"].startswith(("慢慢", "太快")):
      self.speed += min(max(self.usual - self.speed, -0.04), 0.03)
      self.react = 0.25
    else:
      self.react -= 0.05
      if self.react <= 0:
        self.speed = max(0.0, self.speed - 0.1)
    if self.speed == 0 and "掛" in shown["say"] and "P" not in shown["say"] and self.gear != shown["say"][-1]:
      self.gear, self.shift = shown["say"][-1], 0.3
    return shown


class TestTogether(unittest.TestCase):
  def test_few_stops_and_never_out_again(self):
    """On 2027-01-01 the driver was told to stop again and again, up to 21 times here: with hard work the wheel was late, and that looked too close"""
    for effort in (0, 300, 400):
      for speed in (0.4, 0.8, 1.2):
        for seed in range(4):
          with self.subTest(effort=effort, speed=speed, seed=seed), tempfile.TemporaryDirectory() as root, \
               mock.patch.object(ParkGuide, "RESULT", root + "/result"), mock.patch.object(ParkGuide, "STATE", root + "/state"), \
               mock.patch.object(steer, "RESULT_FILE", root + "/result"), mock.patch.object(steer, "STATE_FILE", root + "/state"), \
               mock.patch.object(steer, "ASK_FILE", os.path.join(root, "ask")):
            drive = Together(seed, ("left", "right")[seed % 2], effort, speed)
            place, shown, _ = test_park_guide.TestParkGuide.drive_out(self, drive, drive.side, drive.random.uniform(300, 430), drive.random.uniform(2.8, 4.2))
            self.assertTrue(shown["ready"])
            drive.car.angle, drive.car.now, drive.speed = drive.wheel, drive.now, 0.0
            with mock.patch.object(test_park_guide.module.time, "monotonic", lambda: drive.now):  # noqa: B023
              drive.guide.press({"side": "again"})
            stops, was, stages = 0, False, []
            while (shown := drive.step())["stage"] not in ("done", "end") and drive.now < 700:
              stop = shown["say"].startswith("停")
              stops, was = stops + (stop and not was), stop
              stages.append(shown["stage"])
            self.assertEqual((shown["stage"], drive.guide.by_hand), ("done", False), shown["hint"])
            self.assertLessEqual(stops, 4)
            self.assertNotIn("ahead", stages[stages.index("back"):])
            self.assertLess(math.hypot(*(a - b for a, b in zip(drive.real[:2], place[:2], strict=True))), 0.7)


if __name__ == "__main__":
  unittest.main()
