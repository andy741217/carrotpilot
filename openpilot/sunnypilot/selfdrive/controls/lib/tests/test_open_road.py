"""The rule that would go a little faster on an open road: above all when it must not, and that nothing drives by it"""
import math
import pathlib
import unittest
from types import SimpleNamespace as Obj

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import open_road as rule

V = 30 / 3.6
TS = np.linspace(0.0, 10.0, 33)


def see(v=V, plan=None, edges=(-5.0, 5.0), std=0.7, bend=0.0, accel=0.0, stop=False, prob=0.0):
  plan = np.full(33, v) if plan is None else plan
  xs = TS * v
  return Obj(velocity=Obj(t=TS, x=plan), position=Obj(x=xs, y=bend * xs ** 2 / 2), action=Obj(desiredAcceleration=accel, shouldStop=stop),
             leadsV3=[Obj(prob=prob, x=[20.0])], roadEdges=[Obj(x=xs, y=e + bend * xs ** 2 / 2) for e in edges], roadEdgeStds=[std, std])


def car(**more):
  return Obj(**({"vEgo": V, "leftBlinker": False, "rightBlinker": False, "brakePressed": False, "gasPressed": False, "steeringAngleDeg": 0.0} | more))


def other(x, y, ahead=0.0, left=0.0):
  return Obj(x=x, y=y, ahead=ahead, left=left, sure=True)


def ask(seconds=2.0, CS=None, model=None, lead=None, others=(), radar=True, limit=50, junction=math.inf):
  r, out = rule.OpenRoad(), None
  for i in range(round(seconds * 20) + 1):
    around = Obj(front=radar, corner=radar, vehicles=others)
    out = r.decide(CS or car(), model or see(), lead or Obj(present=False, dRel=0.0), around, limit / 3.6, i / 20, junction)
  return out


class TestOpenRoad(unittest.TestCase):
  def test_an_open_road(self):
    why, fast = ask()
    self.assertEqual(why, "")
    self.assertAlmostEqual(fast * 3.6, 40.0)
    self.assertEqual(ask(1.0), ("waits", None))
    self.assertAlmostEqual(ask(limit=36)[1] * 3.6, 36.0)  # never above what the driver has set

  def test_what_speaks_against_it(self):
    slows = np.linspace(V, 0.0, 33)
    for want, more in {
      "the model slows": [{"model": see(plan=slows)}, {"model": see(stop=True)}, {"model": see(accel=-0.4)}],
      "a car ahead": [{"lead": Obj(present=True, dRel=30.0)}, {"model": see(prob=0.8)}, {"others": [other(25.0, 0.5)]}],
      "somebody crosses": [{"others": [other(20.0, -10.0, left=3.0)]}],
      "somebody comes over": [{"others": [other(20.0, 3.0, 5.0, -1.4)]}],
      "somebody beside us": [{"others": [other(-5.0, -2.3, 10.0)]}],
      "a bend": [{"model": see(bend=1 / 80)}, {"CS": car(steeringAngleDeg=20.0)}],
      "too narrow": [{"model": see(edges=(-5.0, 2.0))}, {"model": see(edges=(-2.0, 5.0))}],
      "the edge is not seen": [{"model": see(std=1.5)}],
      "the driver": [{"CS": car(rightBlinker=True)}, {"CS": car(brakePressed=True)}],
      "no radar": [{"radar": False}], "fast enough": [{"limit": 31}], "too slow": [{"CS": car(vEgo=3.0)}],
      "junction not known": [{"junction": None}], "a junction": [{"junction": 50.0}],
    }.items():
      for q in more:
        with self.subTest(want=want, q=list(q)):
          self.assertEqual(ask(**q), (want, None))

  def test_it_does_not_climb(self):
    """40 after 30, and not 50 after 40"""
    r, v, top = rule.OpenRoad(), V, V
    for i in range(1200):
      _, fast = r.decide(car(vEgo=v), see(v, plan=np.full(33, 0.0) if 300 < i < 340 else None), Obj(present=False, dRel=0.0),
                           Obj(front=True, corner=True, vehicles=()), 50 / 3.6, i / 20, math.inf)
      v = min(v + rule.GENTLE * 0.05, fast) if fast else max(v - 0.02, V)  # without it the model goes back to its own
      top = max(top, v)
    self.assertAlmostEqual(top * 3.6, 40.0, delta=0.1)

  def test_nothing_drives_by_it(self):
    root = pathlib.Path(rule.__file__).parents[5]
    users = [p.name for d in ("openpilot", "tools/ev6") for p in (root / d).rglob("*.py") if "open_road" in p.read_text(errors="ignore")]
    self.assertEqual(sorted(users), ["open_road.py", "open_road_report.py", "test_open_road.py"])


if __name__ == "__main__":
  unittest.main()
