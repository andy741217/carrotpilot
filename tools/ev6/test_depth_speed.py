"""The speed test of the depth model begins only when nothing drives, and nothing else uses the model"""
import importlib.util
import pathlib
import sys
import unittest
from unittest import mock

HERE = pathlib.Path(__file__).parent
spec = importlib.util.spec_from_file_location("depth_speed", HERE / "depth_speed.py")
depth_speed = importlib.util.module_from_spec(spec)
spec.loader.exec_module(depth_speed)
sys.path.insert(0, str(HERE))
import depth_live


class Params(dict):
  get_bool = dict.get


class TestDepthSpeed(unittest.TestCase):
  def test_only_offroad_and_without_the_driving_model(self):
    with mock.patch.object(depth_speed, "driving_model_runs", lambda: False), mock.patch.object(depth_speed, "MODEL", mock.Mock()) as model:
      model.is_file.return_value, model.stat.return_value.st_size = True, 5e7
      self.assertIsNone(depth_speed.problem(Params(OffroadMode=True, IsOffroad=True)))
      for params in (Params(OffroadMode=False, IsOffroad=True), Params(OffroadMode=True, IsOffroad=False), Params()):
        self.assertIsNotNone(depth_speed.problem(params))
      model.stat.return_value.st_size = 133  # not all of it
      self.assertIn("模型檔", depth_speed.problem(Params(OffroadMode=True, IsOffroad=True)))
    with mock.patch.object(depth_speed, "driving_model_runs", lambda: True):
      self.assertIsNotNone(depth_speed.problem(Params(OffroadMode=True, IsOffroad=True)))

  def test_nothing_of_openpilot_uses_it(self):
    root = HERE.parents[1] / "openpilot"
    self.assertEqual([p for p in root.rglob("*.py") if "depth_small" in (s := p.read_text(errors="ignore")) or "depth_speed" in s or "depth_live" in s], [])

  def test_pieces(self):
    self.assertEqual(depth_live.pack([4.0, 4.0, 4.0, 20.0, 1.0], most=9.0), [(0, 2), (2, 3), (3, 4), (4, 5)])
    self.assertEqual(depth_live.pack([]), [])

  def test_the_way_over_usb_is_not_the_work(self):
    own, way = depth_live.net([2.3] * 50 + [4.3, 6.3], 20.3)
    self.assertEqual(way, 2.3)
    self.assertAlmostEqual(sum(own), 18.0)
    self.assertAlmostEqual(own[-1] / own[-2], 2.0)
    self.assertLess(len(depth_live.pack(own, 8.0)), 5)
    self.assertEqual(depth_live.halve([(0, 4), (4, 5), (5, 9)], [12.0, 15.0, 9.0], most=11.0), [(0, 2), (2, 4), (4, 5), (5, 9)])

  def test_the_rehearsal(self):
    steps = []
    work = [(lambda: steps.append("a"), 30.0), (lambda: steps.append("b"), 50.0)]
    driving, done, rounds = depth_live.rehearse(lambda: steps.append("drive"), work, 0.04, tick=0.01)
    self.assertEqual((steps, len(driving), len(done), rounds), (["drive", "a", "drive", "drive", "drive"], 4, 4, 0.5))  # the second never fits

  def test_the_verdict(self):
    fine = [26.0] * 400
    self.assertEqual(depth_live.verdict(fine, fine, [36.0] * 400, 2.5), [])
    self.assertEqual(len(depth_live.verdict(fine, [29.0] * 400, [36.0] * 390 + [48.0] * 10, 1.0)), 3)


if __name__ == "__main__":
  unittest.main()
