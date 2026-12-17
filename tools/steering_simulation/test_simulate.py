import math
import unittest

import simulate as sim


class SimulationTests(unittest.TestCase):
  def test_zero_input_stays_straight(self):
    rows = sim.simulate(lambda t: (10.0, 0.0), 2, sim.BASELINE)
    self.assertTrue(all(abs(r[k]) < 1e-12 for r in rows for k in ('wheel', 'rate', 'curvature', 'cross_track')))

  def test_left_and_right_are_mirrored(self):
    left = sim.simulate(lambda t: sim.turn(t, 1), 9, sim.VARIANT)
    right = sim.simulate(lambda t: sim.turn(t, -1), 9, sim.VARIANT)
    for a, b in zip(left, right):
      for k in ('wheel', 'rate', 'curvature', 'cross_track', 'lateral_accel'):
        self.assertAlmostEqual(a[k], -b[k], places=8)

  def test_actuator_bounds_and_identical_responses(self):
    car = sim.Vehicle()
    a = sim.simulate(lambda t: sim.turn(t, 1), 9, sim.BASELINE, car)
    b = sim.simulate(lambda t: sim.turn(t, 1), 9, sim.BASELINE, car)
    self.assertEqual(a, b)
    for prev, row in zip(a, a[1:]):
      self.assertLessEqual(abs(row['rate']), car.wheel_rate_deg_s + 1e-9)
      self.assertLessEqual(abs(row['rate'] - prev['rate']), car.wheel_accel_deg_s2 * sim.DT + 1e-9)
      self.assertLessEqual(row['tire_usage'], 1)

  def test_steady_state_and_time_step(self):
    for speed in (2.0, 10.0):
      profile = lambda t: (speed, .005)
      a = sim.simulate(profile, 12, sim.BASELINE, dt=.01)[-1]['curvature']
      b = sim.simulate(profile, 12, sim.BASELINE, dt=.005)[-1]['curvature']
      self.assertAlmostEqual(a, .005, delta=.0002)
      self.assertAlmostEqual(a, b, delta=.00001)

  def test_report_and_metrics_are_finite(self):
    runs = [sim.simulate(sim.s_curve, 9, r) for r in (sim.BASELINE, sim.VARIANT)]
    values = [sim.metrics(r) for r in runs]
    self.assertTrue(all(math.isfinite(v) for row in values for v in row.values()))
    document = sim.report({'S 彎': runs}, {'S 彎': values}, sim.Vehicle())
    self.assertIn('data-series=', document)
    self.assertIn('未校準 Kia EV6', document)


if __name__ == '__main__':
  unittest.main()
