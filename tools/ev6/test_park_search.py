"""The creeping search for a parking space: it only slows down, stops at the mark, and never starts again without the driver"""
import unittest
from types import SimpleNamespace as Obj

from openpilot.selfdrive.controls.lib.park_search import CREEP, ParkSearch


class Sm(dict):
  pass


class TestParkSearch(unittest.TestCase):
  def setUp(self):
    self.search = ParkSearch()

  def step(self, mark=None, session=1, stop=False, v=1.0, gas=False, enabled=True, age=0.05, seen=True, frames=1):
    sm = Sm(carState=Obj(vEgo=v, gasPressed=gas), selfdriveState=Obj(enabled=enabled),
            parkSearch=Obj(session=session, hasMark=mark is not None, mark=mark or 0.0, stop=stop))
    sm.seen, sm.logMonoTime = {"parkSearch": seen}, {"parkSearch": (100.0 - age) * 1e9}
    for _ in range(frames):
      speed = self.search.update(sm, 100.0)
    return speed

  def test_creeps_and_stops_at_the_mark(self):
    self.assertEqual(self.step(), CREEP)
    speeds = [self.step(mark) for mark in (9.0, 4.0, 2.0, 1.5, 1.1)]
    self.assertEqual(speeds, sorted(speeds, reverse=True))
    self.assertGreater(speeds[-1], 0.0)
    self.assertEqual(self.step(0.5), 0.0)
    self.assertEqual(self.step(5.0), 0.0)  # another space: not by itself
    self.assertEqual(self.step(5.0, session=2), CREEP)

  def test_everything_that_goes_wrong_holds_the_car(self):
    for case in ({"age": 1.0}, {"seen": False}, {"stop": True}, {"age": -1.0}, {"mark": float("nan"), "stop": True}):
      self.setUp()
      self.step()
      self.assertEqual(self.step(**case), 0.0, case)
      self.assertEqual(self.step(), 0.0, case)  # back again, still held
    self.setUp()
    self.assertEqual(self.step(frames=1700), 0.0)  # 85 m without a space

  def test_the_driver_ends_it(self):
    for case in ({"gas": True}, {"enabled": False}):
      for held in (False, True):
        self.setUp()
        self.step()
        if held:
          self.step(0.3)
        self.assertIsNone(self.step(**case))
        self.assertIsNone(self.step())  # not again with the same press

  def test_does_not_start(self):
    for case in ({"enabled": False}, {"gas": True}, {"v": 8.0}, {"stop": True}, {"age": 2.0}, {"seen": False}):
      self.setUp()
      self.assertIsNone(self.step(**case), case)
      if "age" not in case and "seen" not in case:
        self.assertIsNone(self.step(), case)


if __name__ == "__main__":
  unittest.main()
