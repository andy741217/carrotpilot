"""The speed test of the depth model begins only when nothing drives, and nothing else uses the model"""
import importlib.util
import pathlib
import unittest
from unittest import mock

HERE = pathlib.Path(__file__).parent
spec = importlib.util.spec_from_file_location("depth_speed", HERE / "depth_speed.py")
depth_speed = importlib.util.module_from_spec(spec)
spec.loader.exec_module(depth_speed)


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
    self.assertEqual([p for p in root.rglob("*.py") if "depth_small" in (s := p.read_text(errors="ignore")) or "depth_speed" in s], [])


if __name__ == "__main__":
  unittest.main()
