#!/usr/bin/env python3
"""The T junction rule (t_junction.py) at the edge of a main road, standing, to turn right: three questions, in numbers. Nothing here controls the car.

  PYTHONPATH=. python3 tools/ev6/t_junction_sim.py

Each number is a share of the time. missed: somebody is there within 6.2 s, and the rule does not say so. false: it says so, and nobody is. What the sensors do
in the second table is ASSUMED (SINGLE, BOTH, ECHOES), never measured: it shows which way things go and not how often they happen on the road.
"""
import random
from types import SimpleNamespace as Obj
from unittest import mock

from openpilot.sunnypilot.selfdrive.controls.lib import t_junction as tj
from openpilot.sunnypilot.selfdrive.controls.lib.sight import View

GAP, DT = 6.2, 0.05
SPEEDS = 20, 35, 50          # km/h
SINGLE, BOTH = 0.75, 0.95    # assumed: how often a cycle has him, by the corner radar alone and with the front radar or the camera
WEAK = 0.35                  # assumed: share of the cars of which the corner radar is not sure itself (trust 4)
ECHOES = 0.15                # assumed: echoes per s, 0.5 s long, trust 1 to 4
JUNCTION = tj.Junction(3.0, 1.0, 3, tj.STEM, None, 2, 2, 4.2)


class Seen:
  def __init__(self, limit):
    self.limit = limit

  def get_view_limit(self, direction, lane=3.0):
    return View(self.limit, self.limit, None)


def car(y, speed, number=1, trust=10, sources=2):
  return Obj(number=number, x=2.0, y=y, ahead=0.0, left=-speed / 3.6, length=4.4, trust=trust, sources=sources, sure=True)


def arrives(y, speed):
  return (y - tj.HALF - 2.2) / (speed / 3.6)


class Count:
  def __init__(self):
    self.comes = self.missed = self.free = self.false = 0

  def add(self, comes, said):
    if comes:
      self.comes += 1
      self.missed += not said
    else:
      self.free += 1
      self.false += said

  def __str__(self):
    return f"漏報 {100 * self.missed / max(self.comes, 1):3.0f}%   誤報 {100 * self.false / max(self.free, 1):3.0f}%"


def drive(count, rng, speed, visible, limit, turns_off=None):
  """One car from 120 m to the left until it has passed. visible(y, t): what the sensors say, a list. turns_off: m from us where it leaves the road"""
  rule, y, t = tj.TJunction(), 120.0 + rng.uniform(0, 10), 0.0
  CS, here = Obj(vEgo=0.0, gasPressed=False, brakePressed=False), True
  while y > -10.0 and t < 40.0:
    here = here and not (turns_off is not None and y < turns_off)
    answer = rule.decide(CS, JUNCTION, tj.RIGHT, Obj(vehicles=visible(y, t) if here else visible(None, t), corner=True), t, sight=Seen(limit))
    count.add(here and y > -tj.HALF - 2.2 and arrives(y, speed) < GAP, answer.state == tj.YIELD)
    y, t = y - speed / 3.6 * DT, t + DT


def view(limit, speed, rng, runs=20):
  count = Count()
  for _ in range(runs):
    drive(count, rng, speed, lambda y, t: [car(y, speed)] if y is not None and y < limit else [], limit)
  return count


def fusion(both, rng, runs=60):
  """The same cars and echoes, once by the corner radar alone and once together with another sensor"""
  count = Count()
  for _ in range(runs):
    speed, weak, echo = rng.choice(SPEEDS), rng.random() < WEAK, [-9.0, 0.0]

    def visible(y, t, speed=speed, weak=weak, echo=echo):
      out = []
      if y is not None and y < 28.0 and rng.random() < (BOTH if both else SINGLE):
        out.append(car(y, speed, trust=4 if weak else 8, sources=3 if both else 2))
      if t - echo[0] > 0.5 and rng.random() < ECHOES * DT:
        echo[:] = t, rng.uniform(8, 25)
      if t - echo[0] < 0.5:
        out.append(car(echo[1], 25, number=2, trust=rng.randint(1, 4)))
      return out
    drive(count, rng, speed, visible, 28.0)
  return count


def hidden(dynamic, rng, runs=150):
  """He is seen at 26 m, and behind a standing car from 20 to 8 m. Three of ten turn off there. Only the time from when he was seen first counts"""
  count = Count()
  for _ in range(runs):
    speed, off, first = rng.choice(SPEEDS), rng.choice((None,) * 7 + (16.0,) * 3), []

    def visible(y, t, speed=speed, first=first):
      if y is None or not (20.0 < y < 26.0 or y < 8.0):
        return []
      first.append(t)
      return [car(y, speed)]
    mine = Obj(add=lambda comes, said, first=first: first and count.add(comes, said))
    # with the fixed second nothing is added for what we don't see
    fixed = (mock.patch.object(tj.TJunction, "kept", staticmethod(lambda c, now, sight: tj.UNSEEN)), mock.patch.object(tj, "compensation", lambda *a: 0.0))
    if dynamic:
      drive(mine, rng, speed, visible, 8.0, off)
    else:
      with fixed[0], fixed[1]:
        drive(mine, rng, speed, visible, 8.0, off)
  return count


def main():
  print("1. 看得到多遠（假設雷達在視野內都看得到）")
  for limit in (28, 30, 50, 80):
    print(f"  {limit} m：" + "   ".join(f"時速 {s} 漏 {100 * (c := view(limit, s, random.Random(1))).missed / c.comes:.0f}%" for s in SPEEDS))
  print("2. 單一雷達和融合（感測器表現是假設值，視野 28 m）")
  for both, name in ((False, "只有角雷達"), (True, "融合")):
    print(f"  {name}：{fusion(both, random.Random(2))}")
  print("3. 來車被擋住時（只算看到他之後）")
  for dynamic, name in ((False, "固定 1 秒"), (True, "動態補償")):
    print(f"  {name}：{hidden(dynamic, random.Random(3))}")


if __name__ == "__main__":
  main()
