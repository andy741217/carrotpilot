"""The head's own plan with real speeds: from commaai/openpilot parallax-v3's test_plan.py, whose other tests need parts that are not here."""
from pathlib import Path

import numpy as np

from openpilot.selfdrive.modeld.parallax.heads import head as head_module


def test_plan_with_real_speeds():
  """logged frames of a fit whose plan holds the real speeds (path_own_speed.npz: the net's plan outputs, the measured speed, and the path
  that the training code makes of them): the car makes the same path"""
  with np.load(Path(__file__).with_name("path_own_speed.npz")) as z:
    frames = {k: z[k] for k in z.files}
  model = head_module.Head()
  model.params = model.params | {k: frames[k] for k in ("plan_mean", "plan_std", "plan_horizons")} | {"plan_own_speed": np.ones(1, np.float32)}
  for plan, speed, expected in zip(frames["plan"], frames["speed"], frames["path"], strict=True):
    model.plan = plan
    path = model.path(speed)
    np.testing.assert_array_equal(path[:, 0], frames["plan_horizons"])
    np.testing.assert_allclose(path[:, 1:], expected, atol=2e-4)
    # another measured speed moves every speed by the same amount and changes nothing else but the distance
    faster = model.path(speed + 3.)
    np.testing.assert_allclose(faster[:, 3] - path[:, 3], 3., atol=1e-4)
    np.testing.assert_array_equal(faster[:, [2, 4, 5]], path[:, [2, 4, 5]])
