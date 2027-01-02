"""Who slows us down: the right name for the log and the screen"""
import math
import unittest

from openpilot.sunnypilot.selfdrive.controls.lib.slow_reason import SlowReason

BASE = [(0.8, "lead"), (1.0, "cruise"), (0.5, "model")]


class TestSlowReason(unittest.TestCase):
  def check(self, by, accel, *args, **kwargs):
    r = SlowReason()
    r.update(*args, **kwargs)
    self.assertEqual((r.by, r.accel), (by, accel))
    return r

  def test_names(self):
    self.check("model", 0.5, BASE, {})
    r = self.check("crossTraffic", -2.0, BASE, {"crossTraffic": -2.0, "cutIn": -1.0}, why={"crossTraffic": "5 m ahead"})
    self.assertEqual((r.without, r.why), (0.5, "5 m ahead"))
    self.check("lead", -3.0, [(-3.0, "lead"), *BASE[1:]], {"crossTraffic": -2.0})  # ours asks too, but not for the least
    self.check("model", 0.5, BASE, {"merge": 0.48})  # takes nothing away

  def test_speeds(self):
    slow = [(0.5, "lead"), (-0.8, "cruise"), (0.5, "model")]
    self.assertTrue(math.isnan(self.check("navTurn", -0.8, slow, {}, "navTurn").without))
    self.check("cruise", -0.8, slow, {})
    self.check("model", 0.5, BASE, {}, "navTurn")

  def test_off(self):
    self.check("", 0.0, BASE, {"crossTraffic": -2.0}, off=True)


if __name__ == "__main__":
  unittest.main()
