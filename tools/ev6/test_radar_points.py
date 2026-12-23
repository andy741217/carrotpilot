"""The radar points published by card must survive adding or removing side-lane tracks."""
import ast
import unittest
from pathlib import Path

from opendbc.car import structs

ROOT = Path(__file__).resolve().parents[2] / "openpilot/selfdrive"


def load(path, name, **namespace):
  code = ast.parse((ROOT / path).read_text())
  body = [n for n in code.body if isinstance(n, ast.FunctionDef) and n.name == name]
  exec(compile(ast.Module(body=body, type_ignores=[]), path, "exec"), namespace)
  return namespace[name]


def point(number, d, source="frontRadar"):
  p = structs.RadarData.RadarPoint()
  p.trackId, p.dRel, p.yRel, p.vRel, p.measured, p.radarSource = number, d, 0.5, -1.0, True, source
  return p


class TestRadarPoints(unittest.TestCase):
  def setUp(self):
    self.with_points = load("car/radar_points.py", "with_points", structs=structs)
    self.data = structs.RadarData()
    self.data.errors.radarFault = True
    self.data.points = self.data.displayPoints = [point(40, 5.0), point(0, 6.0, "scc"), point(2000, 1.7, "corner430")]

  @staticmethod
  def rows(points):
    return [(p.trackId, round(p.dRel, 2), str(p.radarSource), p.measured) for p in points]

  def test_add(self):
    before = self.rows(self.data.points)
    result = self.with_points(self.data, list(self.data.points) + [point(2001, 3.0, "corner430")], self.data.displayPoints)
    self.assertEqual(self.rows(result.points), before + [(2001, 3.0, "corner430", True)])
    self.assertEqual(self.rows(result.displayPoints), before)
    self.assertTrue(result.errors.radarFault)

  def test_remove_then_add(self):
    def keep(points):
      return [p for p in points if p.trackId != 2000]
    result = self.with_points(self.data, keep(self.data.points), keep(self.data.displayPoints))
    result = self.with_points(result, list(result.points) + [point(2000, 1.8, "corner430")], result.displayPoints)
    self.assertEqual([p.trackId for p in result.points], [40, 0, 2000])
    self.assertAlmostEqual(result.points[0].dRel, 5.0)

  def test_card_never_assigns_in_place(self):
    code = ast.parse((ROOT / "car/card.py").read_text())
    targets = [t for n in ast.walk(code) if isinstance(n, ast.Assign) for t in n.targets]
    self.assertFalse([t for t in targets if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == "RD"])


if __name__ == "__main__":
  unittest.main()
