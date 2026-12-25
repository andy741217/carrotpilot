#!/usr/bin/env python3
"""在 comma 公開的行車紀錄裡，找 DRV 自己有亮 HDA 的車，印出當時導航送了什麼。只下載和讀檔，不連 CAN、不送任何訊息。

停車後：cd /data/openpilot && python3 -m tools.ev6.hda_find        （找到 3 段或看完 60 段就停）
"""
import random
import sys
from collections import Counter, defaultdict

from tools.ev6.nav_check import bits, fields

PLATFORMS = ("KIA_EV6", "HYUNDAI_IONIQ_5", "GENESIS_GV60_EV_1ST_GEN")
# 位址: 內容從第幾個 byte 開始；前面是校驗碼和計數器
NAVI = {0x380: 3, 0x4A3: 0, 0x4B4: 0, 0x4B5: 0, 0x4B8: 0, 0x4B9: 0, 0x4BA: 0, 0x4BE: 0, 0x4BF: 0, 0x4DE: 0, 0x1FA: 3}
FIND, LOOK = 3, 60


class Segment:
  """What one minute of a car had while HDA of its own ADAS ECU was on, and while it was off."""
  def __init__(self, events):
    self.states = Counter()
    self.seen = {True: defaultdict(Counter), False: defaultdict(Counter)}
    hda = None  # not known yet
    for event in events:
      if event.which() != "can":
        continue
      for frame in event.can:
        if frame.src > 2:  # sent by openpilot
          continue
        dat = bytes(frame.dat)
        if frame.address == 0x1E0 and len(dat) >= 8:
          hda = bits(dat, 30, 2) != 0
          self.states[hda] += 1
        elif frame.address in NAVI and hda is not None:
          self.seen[hda][frame.address, frame.src][dat[NAVI[frame.address]:]] += 1

  @property
  def on(self):
    return self.states[True] / max(sum(self.states.values()), 1)

  def report(self):
    out = []
    for state, name in ((True, "HDA 亮"), (False, "HDA 沒亮")):
      if not self.states[state]:
        continue
      out.append(f"  {name}時：")
      for (addr, src), payloads in sorted(self.seen[state].items()):
        out.append(f"    0x{addr:03X} bus{src} {sum(payloads.values())} 筆，{len(payloads)} 種")
        for payload, n in payloads.most_common(3):
          out.append(f"      x{n} {payload.hex()} {fields(addr, bytes(NAVI[addr]) + payload)}".rstrip())
    return out


def search(segments, read, find=FIND, look=LOOK):
  states = Counter()
  for i, (platform, name) in enumerate(segments[:look]):
    try:
      segment = Segment(read(name))
    except Exception as e:
      states["讀不到"] += 1
      print(f"{i + 1}. 讀不到 {name}：{e!r}"[:200], flush=True)
      if states["讀不到"] >= 5 and len(states) == 1:
        print("連續讀不到，請確認 C4 有連上網路。")
        break
      continue
    state = "亮過" if segment.on else "沒亮" if segment.states else "沒有 0x1E0"
    states[state] += 1
    print(f"{i + 1}. {platform} HDA {state}", flush=True)
    if segment.on:
      print("\n".join([f"★ {name} 亮 {100 * segment.on:.0f}% 的時間", *segment.report()]), flush=True)
      if states["亮過"] >= find:
        break
  print("總結：" + ("，".join(f"{k} {n} 段" for k, n in states.items()) or "沒有可以看的紀錄"))
  return states


def main():
  sys.path.insert(0, "/data/openpilot")
  from openpilot.tools.lib.comma_car_segments import get_comma_car_segments_database, get_url
  from openpilot.tools.lib.logreader import LogReader

  def read(name):
    route, segment = name.rsplit("/", 1)
    return LogReader(get_url(route, segment))

  database = get_comma_car_segments_database()
  segments = []
  for platform in PLATFORMS:
    names = sorted(database.get(platform, []))
    random.Random(0).shuffle(names)  # not one car after another, but the same each time
    print(f"{platform}：{len(names)} 段")
    segments += [(i, platform, name) for i, name in enumerate(names)]
  search([s[1:] for s in sorted(segments)], read)


if __name__ == "__main__":
  main()
