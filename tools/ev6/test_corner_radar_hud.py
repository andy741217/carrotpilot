"""Offline tests for the Mici EV6 corner-radar display filter."""
import ast
import math
import unittest
from pathlib import Path
from types import SimpleNamespace


class TestCornerRadarHud(unittest.TestCase):
  def test_filters_and_keeps_both_sides(self):
    path = Path(__file__).resolve().parents[2] / "openpilot/selfdrive/ui/mici/onroad/model_renderer.py"
    code = ast.parse(path.read_text())
    functions = list(node for node in code.body if isinstance(node, ast.FunctionDef) and node.name in ("adjacent_corner_tracks", "adjacent_corner_targets"))
    namespace = {"np": SimpleNamespace(isfinite=math.isfinite)}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(path), "exec"), namespace)

    def point(source, d, y):
      return SimpleNamespace(radarSource=source, dRel=d, yRel=y)

    points = [point("corner180", 8, -3), point("corner235", 12, 3),
              point("frontRadar", 6, 3), point("corner430", -1, 3),
              point("corner180", 10, 0), point("corner235", float("nan"), 3)]
    self.assertEqual(namespace["adjacent_corner_tracks"](points), [(8, -3), (12, 3)])
    self.assertEqual(namespace["adjacent_corner_targets"](points), {"L": 12, "R": 8})
    dense_right = [point("corner180", i, -3) for i in range(2, 20)]
    self.assertEqual(namespace["adjacent_corner_targets"](dense_right + [point("corner235", 40, 3)]),
                     {"R": 2, "L": 40})


if __name__ == "__main__":
  unittest.main()
