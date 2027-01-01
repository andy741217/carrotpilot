"""One vehicle, one target: the camera's double of a radar target goes, everything else stays"""
import random
import unittest

from openpilot.selfdrive.controls.lib.radar_merge import CAMERA, RADAR, RadarMerge


class TestRadarMerge(unittest.TestCase):
  def setUp(self):
    self.merge, self.t = RadarMerge(), 100.0

  def go(self, *points):
    self.t += 0.05
    return self.merge.update([(n, s, d, y, v) for n, s, d, y, v in points], self.t)

  def test_the_double_goes_and_the_radar_counts(self):
    for d in (20.0, 40.0, 80.0):
      for share in (-0.12, 0.1):
        out = self.go((40, RADAR, d, 0.2, -3.0), (1400, CAMERA, d * (1 + share), 0.5, -3.8))
        self.assertEqual(out, {40: [d, 0.2, -3.0]})

  def test_what_only_one_sees_stays(self):
    points = [(40, RADAR, 40.0, 0.0, -3.0), (1400, CAMERA, 25.0, 0.0, -3.0), (1401, CAMERA, 40.0, 3.4, -3.0), (1402, CAMERA, 40.0, 0.0, 3.0),
              (0, "scc", 39.0, 0.0, -3.0)]
    self.assertEqual(set(self.go(*points)), {40, 1400, 1401, 1402, 0})

  def test_a_scooter_before_a_standing_car_shows_when_we_come_near(self):
    seen = []
    for i in range(300):
      d = 60.0 - i * 0.15
      out = self.go((40, RADAR, d, 0.0, -3.0), (1400, CAMERA, d - 3.0, 0.0, -3.0))
      seen.append((d, 1400 in out))
    self.assertTrue(all(there for d, there in seen if d < 21.0))

  def test_goes_on_where_the_radar_had_it(self):
    random.seed(1)
    d, last = 70.0, None
    for i in range(200):
      d -= 0.2
      points = [(1400, CAMERA, d * 0.88 + random.gauss(0, 0.1), 0.1, -4.0)]
      if not 60 <= i < 75:
        points.append((40, RADAR, d, 0.0, -4.0))
      out = self.go(*points)
      self.assertEqual(set(out), {40})
      if last is not None:
        self.assertLess(abs(out[40][0] - last), 1.0)
      last = out[40][0]

  def test_the_radar_is_gone_for_good(self):
    for _ in range(20):
      self.go((40, RADAR, 50.0, 0.0, 0.0), (1400, CAMERA, 45.0, 0.0, 0.0))
    out = [self.go((1400, CAMERA, 45.0, 0.0, 0.0)) for _ in range(80)]
    self.assertEqual([set(o) for o in (out[0], out[30], out[-1])], [{40}, {1400}, {1400}])
    self.assertEqual(out[-1][1400][0], 45.0)
    steps = [next(iter(o.values()))[0] for o in out]
    self.assertLess(max(abs(a - b) for a, b in zip(steps, steps[1:])), 0.3)

  def test_two_cameras_objects_never_share_a_number(self):
    for _ in range(5):
      self.go((40, RADAR, 50.0, 0.0, 0.0), (1400, CAMERA, 48.0, 0.0, 0.0), (1401, CAMERA, 52.0, 0.3, 0.0))
    self.assertEqual(len(self.go((1400, CAMERA, 48.0, 0.0, 0.0), (1401, CAMERA, 52.0, 0.3, 0.0))), 2)


if __name__ == "__main__":
  unittest.main()
