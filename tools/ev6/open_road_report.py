#!/usr/bin/env python3
"""What the first rule of the decision layer (open_road.py) would have done on recorded drives. Nothing here or there controls the car.

  python3 tools/ev6/open_road_report.py rlog.zst [rlog.zst ...]

The logs do not say where the junctions are, so it is asked as if there were none: each place that it names has to be looked at in the film."""
import argparse
import collections
import math
import sys

from openpilot.selfdrive.car.all_aroundd import Fusion, frames
from openpilot.sunnypilot.selfdrive.controls.lib.open_road import OpenRoad

WORDS = {"": "會補速", "the model slows": "模型想減速", "a car ahead": "前面有車", "the edge is not seen": "路緣看不清", "a bend": "彎道",
         "too narrow": "路太窄", "somebody crosses": "有車橫過", "somebody comes over": "有車靠過來", "somebody beside us": "旁邊有車",
         "waits": "條件剛成立，等 1.5 秒", "the driver": "駕駛在操作",
         "fast enough": "已經夠快", "too slow": "太慢，不評估", "no radar": "雷達沒資料", "a junction": "快到路口", "junction not known": "不知道路口在哪"}


def decisions(messages):
  """(s, m/s, reason, m/s or None, m/s^2 that openpilot asked for) while openpilot has the speed"""
  fusion, rule, got, around, due, begin = Fusion(), OpenRoad(), {}, None, 0.0, None
  fusion.narrow = fusion.merge = None
  for m in messages:
    what, t = m.which(), m.logMonoTime * 1e-9
    begin = t if begin is None else begin
    if what == "can":
      for address, data in frames(m):
        fusion.frame(t, address, data)
      if "carState" in got and t >= due:
        due, around = t + 0.0475, fusion.step(t, got["carState"]).as_reader().allAround
    elif what in ("carState", "radarState", "carControl", "longitudinalPlan", "modelV2"):
      got[what] = getattr(m, what)
      if what == "modelV2" and len(got) == 5:
        CS = got["carState"]
        why, fast = rule.decide(CS, got[what], got["radarState"].leadOne, around, CS.vCruise / 3.6, t, junction=math.inf)
        if got["carControl"].longActive:
          yield t - begin, CS.vEgo, why, fast, got["longitudinalPlan"].aTarget


def places(rows):
  """[(first, last of it)] where it would go faster"""
  out = []
  for r in rows:
    if r[3] is not None:
      if out and r[0] - out[-1][1][0] < 0.3:
        out[-1][1] = r
      else:
        out.append([r, r])
  return out


def main():
  from openpilot.tools.lib.logreader import LogReader
  parser = argparse.ArgumentParser()
  parser.add_argument("logs", nargs="+")
  for path in parser.parse_args().logs:
    rows = list(decisions(sorted(LogReader(path), key=lambda m: m.logMonoTime)))
    print(path)
    for why, n in collections.Counter(r[2] for r in rows).most_common():
      print(f"  {WORDS[why]}：{n * 0.05:.1f} 秒")
    for a, b in places(rows):
      print(f"  → {a[0]:.1f} 到 {b[0]:.1f} 秒：{a[1] * 3.6:.0f} 想開到 {a[3] * 3.6:.0f} km/h，請看影片有沒有路口")


if __name__ == "__main__":
  sys.exit(main())
