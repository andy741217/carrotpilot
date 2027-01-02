#!/usr/bin/env python3
"""Runs recorded drives through overtake_shadow.py again and counts where it was right and where not. On a computer, needs openpilot's environment:

  python3 tools/ev6/overtake_report.py rlog.zst [rlog.zst ...] [--json out.json]

Without labels by hand it can count what the recording itself tells: who turns up where a moment before the place was called FREE, who is lost,
how far away those from behind were when they were seen first, and whether those that were foreseen to come beside us did. Who was never reported stays
unknown to it: only a film or a person can tell."""
import argparse
import collections
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from openpilot.system.mapweb import overtake_shadow as S
from openpilot.system.mapweb.overtake_recorder import EVERY, Watch, look
from openpilot.system.mapweb.surround import GOOD

NEEDS = ("can", "carState", "modelV2", "radarState", "customReservedRawData2", "carControl", "longitudinalPlan")
DIRECTIONS = "左前", "正前", "右前", "左側", "右側", "左後", "正後", "右後"
JOINS = 1.0  # s that two recordings may be apart to be one drive


def steps(messages):
  """(s, frame) five times a second out of messages in their order. The fused vehicles are made anew out of the CAN, as today's openpilot would"""
  from openpilot.selfdrive.car.all_aroundd import Fusion, frames
  fusion, shadow, got, next_fusion, next_look = Fusion(), S.Shadow(), {}, 0.0, 0.0
  fusion.merge = fusion.narrow = None
  for m in messages:
    now, name = m.logMonoTime * 1e-9, m.which()
    if name not in NEEDS:
      continue
    if name != "can":
      got[name] = getattr(m, name), now
      continue
    for address, data in frames(m):
      fusion.frame(now, address, data)
    if "carState" in got and now >= next_fusion:
      next_fusion = now + 0.0475
      got["allAround"] = fusion.step(now, got["carState"][0]).as_reader().allAround, now
    if now >= next_look:
      next_look = now + EVERY
      step = look(shadow, got, now)
      if step is not None:
        yield now, step, shadow.cars


def cell(step, lane, x):
  i = int((x - S.BACK) // S.CELL)
  return int(step["view"][lane][i]) if 0 <= i < S.CELLS else S.UNKNOWN


class Count:
  def __init__(self):
    self.n = self.fast = 0
    self.verdicts, self.rules, self.pairs, self.blind = (collections.Counter() for _ in range(4))
    self.cells = [collections.Counter() for _ in S.LANES]
    self.surprise, self.lost, self.first, self.lamps = [], 0, {}, []
    self.known, self.before, self.lit = {}, None, False
    self.watch, self.marks, self.good = Watch(), [], [0] * 8
    self.foreseen = []  # [s, number, s when it should be beside us, did it]

  def take(self, t, step, cars=()):
    self.n += 1
    self.marks += [[round(t, 1), *q] for q in self.watch.look(t, step, cars)]
    for i, q in enumerate(step["eight"]):
      self.good[i] += q[0] == GOOD
    cars = {k[0]: k for k in step["cars"] if k[8]}
    if step["v"] > S.MIN_SPEED:
      self.fast += 1
      danger = step["verdict"] in (S.CONFLICT, S.CLOSE)
      self.verdicts[step["verdict"]] += 1
      self.rules[step["rule"] or "-"] += 1
      self.pairs["both" if danger and step["rule"] else "only shadow" if danger else "only what drives" if step["rule"] else "neither"] += 1
      self.blind.update(step["blind"])
      for count, row in zip(self.cells, step["view"], strict=True):
        count.update(row)
      self.surprises(t, step, cars)
      if step["signal"] and not self.lit:
        self.lamps.append({"t": round(t, 1), "speed": round(step["v"] * 3.6), **{k: step[k] for k in ("verdict", "when", "who", "blind", "rule")}})
      self.expect(t, step, cars)
    self.lit = step["signal"]
    for number, k in cars.items():
      if k[1] < -10.0 and k[3] > 2.0 and 1.5 < k[2] < 5.5 and number not in self.first:
        gap = -(k[1] + k[5] / 2) - S.OURS[0]
        self.first[number] = [round(gap), round(k[3] * 3.6), round(gap / k[3], 1)]
    self.known, self.before = cars, step

  def surprises(self, t, step, cars):
    if self.before is None:
      return
    for number, k in cars.items():
      if number in self.known or any(q[0] == number for q in self.before["cars"]):
        continue  # known before, even if not for sure
      for i, lane in enumerate(S.LANES):
        if abs(k[2] - lane) < S.WIDTH / 2:
          self.surprise.append({"t": round(t, 1), "lane": i, "x": round(k[1]), "was": cell(self.before, i, k[1] - k[3] * EVERY)})
    self.lost += len(step["lost"]) > len(self.before["lost"])

  def expect(self, t, step, cars):
    """Those behind in the left lane that should be beside us within 2 to 8 s: are they, when it is time"""
    for q in self.foreseen:
      k = cars.get(q[1])
      if q[3] is None and k is not None and abs(k[1] + 2.3) < 5.0:
        q[3] = round(t - q[0], 1)
    who = step["who"]
    if who and not who[4] and who[3] and 2.0 < who[3] < 8.0 and not any(q[1] == who[0] for q in self.foreseen):
      self.foreseen.append([t, who[0], who[3], None])

  def result(self) -> dict:
    share = lambda c: {k: round(v / max(sum(c.values()), 1), 3) for k, v in c.most_common()}  # noqa: E731
    names = {"0": "unknown", "1": "free", "2": "occupied"}
    near = sorted(q[0] for q in self.first.values())
    return {"seconds": round(self.n * EVERY), "seconds_fast": round(self.fast * EVERY), "verdicts": share(self.verdicts), "what_drives_says": share(self.rules),
            "compared": share(self.pairs), "blind": dict(self.blind), "view": {n: {names[k]: v for k, v in share(c).items()} for n, c in
                                                                               zip(("third", "left", "right", "own"), self.cells, strict=True)},
            "turned_up": dict(collections.Counter(names[str(q["was"])] for q in self.surprise)),
            "turned_up_in_free": [q for q in self.surprise if q["was"] == S.FREE],
            "moments": self.marks, "seen_well": {name: round(n / max(self.n, 1), 2) for name, n in zip(DIRECTIONS, self.good, strict=True)},
            "lost": self.lost, "from_behind": {"n": len(near), "first_seen_m": near, "each": list(self.first.values())},
            "foreseen": [{"should": q[2], "was": q[3]} for q in self.foreseen], "lamps": self.lamps}


def text(r) -> str:
  def part(q):
    return "、".join(f"{k} {v * 100:.0f}%" for k, v in q.items())
  out = [f"紀錄 {r['seconds']} 秒，時速 60 以上 {r['seconds_fast']} 秒"]
  out.append("看得清的時間：" + part(r["seen_well"]))
  out.append("值得看的時刻：" + ("、".join(f"{t} 秒 {why}" + (f" {number} 號" if number else "") for t, why, number in r["moments"]) or "沒有"))
  if not r["seconds_fast"]:
    return "\n".join([*out, "沒有時速 60 以上的資料，不評估超車"])
  out += [f"影子評估：{part(r['verdicts'])}", f"現有程式：{part(r['what_drives_says'])}", f"兩者比較：{part(r['compared'])}"]
  out += [f"{name}：{part(r['view'][key])}" for name, key in (("第三車道", "third"), ("左車道", "left"), ("右車道", "right"))]
  out += [f"突然出現的車，原本那格標成：{r['turned_up'] or '沒有'}", f"其中標成 FREE（錯標）：{len(r['turned_up_in_free'])} 次", f"追丟：{r['lost']} 次"]
  q = r["from_behind"]
  out.append(f"左後追上來的車 {q['n']} 台，第一次看到的距離：{q['first_seen_m']} m")
  done = [f for f in r["foreseen"] if f["was"] is not None]
  out.append(f"預測會到旁邊 {len(r['foreseen'])} 次，真的到了 {len(done)} 次" + "".join(f"；預測 {f['should']} 秒、實際 {f['was']} 秒" for f in done))
  out += [f"打左燈 {q['t']} 秒，時速 {q['speed']}：影子 {q['verdict']}，現有程式 {q['rule'] or '可以'}" for q in r["lamps"]]
  return "\n".join(out)


def read(paths):
  """Recordings in the order of their time, those that follow each other as one drive"""
  from openpilot.tools.lib.logreader import LogReader
  logs = sorted(([m for m in LogReader(p) if m.which() in NEEDS] for p in paths), key=lambda q: q[0].logMonoTime)
  drives = []
  for log in logs:
    log.sort(key=lambda m: m.logMonoTime)
    if drives and 0 <= (log[0].logMonoTime - drives[-1][-1].logMonoTime) * 1e-9 < JOINS:
      drives[-1] += log
    else:
      drives.append(log)
  return drives


def report(messages) -> dict:
  count, begin = Count(), None
  for t, step, cars in steps(messages):
    begin = t if begin is None else begin
    count.take(t - begin, step, cars)
  return count.result()


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("rlog", nargs="+")
  parser.add_argument("--json")
  args = parser.parse_args()
  results = [report(drive) for drive in read(args.rlog)]
  for r in results:
    print(text(r) + "\n")
  if args.json:
    Path(args.json).write_text(json.dumps(results, ensure_ascii=False, indent=1))


if __name__ == "__main__":
  assert math
  main()
