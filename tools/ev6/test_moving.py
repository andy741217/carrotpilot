import unittest

from openpilot.selfdrive.car.moving import Movers, ground_speed, turn_rate


class TestMoving(unittest.TestCase):
  def run_for(self, movers, start, seconds, speed, v_ego=8.0):
    for i in range(round(seconds * 20) + 1):
      out = movers.update([("a", speed)], v_ego, start + i / 20)
    return "a" in out

  def test_has_to_drive(self):
    m = Movers()
    self.assertFalse(self.run_for(m, 0.0, 3.0, 0.3))    # parked
    self.assertFalse(self.run_for(m, 3.05, 0.9, 3.0))   # a jump of 2.7 m
    self.assertFalse(self.run_for(m, 4.0, 0.5, -3.0))   # and back
    self.assertTrue(self.run_for(m, 5.0, 1.0, 6.0))     # drives
    self.assertTrue(self.run_for(Movers(), 0.0, 0.3, -20.0))  # oncoming

  def test_stops(self):
    m = Movers()
    self.run_for(m, 0.0, 1.0, 6.0)
    self.assertTrue(self.run_for(m, 1.05, 60.0, 0.0, v_ego=0.0))  # queue at a light
    self.assertTrue(self.run_for(m, 61.1, 1.5, 0.0))
    self.assertFalse(self.run_for(m, 62.65, 1.0, 0.0))            # we drive past it
    m = Movers(standing=float("inf"))
    self.run_for(m, 0.0, 1.0, 6.0)
    self.assertTrue(self.run_for(m, 1.05, 60.0, 0.0))

  def test_turning(self):
    turn = turn_rate(8.0, 110.0)
    self.assertAlmostEqual(turn, 0.33, 2)
    self.assertAlmostEqual(ground_speed(-8.0 + turn * 6.0, 6.0, 8.0, turn), 0.0)


if __name__ == "__main__":
  unittest.main()
