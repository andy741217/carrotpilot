import unittest

import numpy as np

from follow import Follow


def rows(kmh, lag, seconds=60, amplitude=20.0, wobble=0.0, hand=None, period=9.0, active=1.0):
  t = np.arange(0, seconds, 0.04)
  asked = amplitude * np.sin(2 * np.pi * t / period)
  wheel = amplitude * np.sin(2 * np.pi * (t - lag) / period) + wobble * np.sin(2 * np.pi * 0.8 * t)
  r = np.zeros((len(t), 10))
  r[:, 0], r[:, 1], r[:, 2], r[:, 3], r[:, 4], r[:, 6] = 1000 + t, kmh / 3.6, wheel, asked, asked, active
  if hand:
    held = (t > hand[0]) & (t < hand[1])
    r[held, 7], r[held, 2] = 1, r[held, 2] + 100
  return r


class TestFollow(unittest.TestCase):
  def test_the_lag_of_each_speed(self):
    f = Follow()
    for kmh, lag in ((30, 0.3), (60, 0.3), (75, 0.46), (100, 0.6)):
      f.add(rows(kmh, lag))
    self.assertEqual([b["lag"] for b in f.report()["bands"]], [0.3, 0.3, 0.46, 0.6])
    self.assertTrue(all(b["wobble"] is None and b["minutes"] == 1.0 for b in f.report()["bands"]))

  def test_the_wobble_on_a_straight_road(self):
    f = Follow()
    f.add(rows(60, 0.0, 120, amplitude=0.5, wobble=0.4, period=60.0))
    band = f.report()["bands"][1]
    self.assertIsNone(band["lag"])
    self.assertAlmostEqual(band["wobble"], 0.4 / 2 ** 0.5, delta=0.04)
    self.assertLess(band["asked"], 0.02)

  def test_the_hand_does_not_count(self):
    f = Follow()
    f.add(rows(60, 0.3, 80, hand=(30, 35)))
    self.assertEqual(f.report()["bands"][1]["lag"], 0.3)
    self.assertLess(f.report()["bands"][1]["gap"], 5)

  def test_small_corrections_on_a_straight_road_are_no_lag(self):
    f = Follow()
    f.add(rows(44, 0.88, 120, amplitude=3.0, period=2.5))
    band = f.report()["bands"][1]
    self.assertEqual((band["lag"], band["gap"], band["curveSeconds"]), (None, None, 0))

  def test_a_gentle_bend_still_counts(self):
    f = Follow()
    f.add(rows(60, 0.4, 60, amplitude=6.0))
    self.assertEqual(f.report()["bands"][1]["lag"], 0.4)

  def test_too_little_says_nothing(self):
    f = Follow()
    f.add(rows(60, 0.3, 8))
    f.add(rows(60, 0.3, 60, active=0.0))
    f.add(rows(60, 0.3, 0.04))
    band = f.report()["bands"][1]
    self.assertEqual((band["lag"], band["gap"], band["wobble"], band["minutes"]), (None, None, None, 0.1))


if __name__ == "__main__":
  unittest.main()
