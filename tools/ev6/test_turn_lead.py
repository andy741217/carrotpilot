"""Low-speed leads in turns: a target that only the radar sees has to be near the planned path (radard, Ev6TurnLeadCheck)."""
import ast
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np

SOURCE = (Path(__file__).resolve().parents[2] / "openpilot/selfdrive/controls/radard.py").read_text()


def load():
  """The pieces under test, without the message queues that radard imports."""
  code = ast.parse(SOURCE)
  keep = [n for n in code.body if (isinstance(n, ast.FunctionDef) and n.name == "planned_path") or (isinstance(n, ast.ClassDef) and n.name == "Track")
          or (isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) and t.id.isupper() for t in n.targets) and isinstance(n.value, ast.Constant))]
  space = {"np": np, "FirstOrderFilter": lambda *args: Obj(x=1.5, update=lambda v: None), "DT_MDL": 0.05, "KalmanParams": object, "Any": object,
           "KF1D": lambda *args: Obj(x=[[0.0], [0.0]]), "capnp": Obj(_DynamicStructReader=object)}
  exec(compile(ast.Module(body=keep, type_ignores=[]), "radard", "exec"), space)
  return space


R = load()


def lead(d, y, path=None, number=40, v=3.0):
  track = R["Track"](number, 0.0, Obj(A=0, C=0, K=0))
  track.dRel, track.yRel = d, y
  return track.potential_low_speed_lead(v, path)


def bend(radius, length=30.0):
  """Model path: forward and right, from the camera."""
  x = np.linspace(0.0, min(length, abs(radius) * 0.9), 33)
  return R["planned_path"](Obj(position=Obj(x=list(x), y=list(math.copysign(1, radius) * (abs(radius) - np.sqrt(radius ** 2 - x ** 2))))))


class TestTurnLead(unittest.TestCase):
  def test_right_turn(self):
    path = bend(12.0)
    self.assertTrue(lead(8.0, 0.2))               # as it is without the check
    self.assertFalse(lead(8.0, 0.2, path))        # straight ahead, but we turn away to the right
    self.assertTrue(lead(2.5, -0.5, path))        # right in front of the bumper
    self.assertFalse(lead(8.0, -4.8, path))       # on the path, but it was no lead before: the check only ever takes away

  def test_left_turn(self):
    self.assertFalse(lead(8.0, -0.2, bend(-12.0)))

  def test_straight_road_and_wide_bend(self):
    for y in (-0.9, 0.0, 0.9):
      self.assertTrue(lead(15.0, y, bend(1e6)))
    self.assertTrue(lead(15.0, -0.5, bend(150.0)))

  def test_kept_when_unsure(self):
    self.assertTrue(lead(8.0, 0.0, bend(12.0), number=R["SCC_TRACK_ID"]))
    self.assertTrue(lead(20.0, 0.0, bend(12.0, length=5.0)))  # the plan ends before it
    for x, y in (([], []), ([0.0], [0.0]), ([0.0, 1.0], [0.0]), ([0.0, 2.0, 1.0], [0.0] * 3), ([0.0, float("nan")], [0.0, 0.0])):
      self.assertIsNone(R["planned_path"](Obj(position=Obj(x=x, y=y))))

  def test_speed(self):
    self.assertFalse(lead(8.0, 0.0, v=4.1))

  def test_off_by_default(self):
    keys = (Path(__file__).resolve().parents[2] / "openpilot/common/params_keys.h").read_text()
    self.assertIn('{"Ev6TurnLeadCheck", {PERSISTENT | BACKUP, BOOL, "0"}}', keys)
    self.assertIn("turn_lead_check: bool = False", SOURCE)


if __name__ == "__main__":
  unittest.main()
