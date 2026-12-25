#!/usr/bin/env python3
"""在 comma 公開的行車紀錄裡，找 DRV 自己有亮 HDA 的車，印出當時導航送了什麼。只下載和讀檔，不連 CAN、不送任何訊息。

停車後：cd /data/openpilot && python3 -m tools.ev6.hda_find        （找到 3 段或看完 60 段就停）
        python3 -m tools.ev6.hda_find when   （找 HDA 剛好亮起或熄滅的瞬間，看前幾秒是什麼變了）
"""
import os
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


CHANGES = {0x380: 3, 0x4A3: 0, 0x4B9: 0}  # those whose whole content is told
BEFORE, AFTER = 6.0, 1.0  # s around a change of HDA
RATE = 20  # Hz of 0x1E0
FIND_CHANGES, LOOK_CHANGES = 6, 150


class Changes:
  """When HDA of the car's own ADAS ECU came on or went off, and what else changed around it."""
  def __init__(self, events):
    self.now, self.log, self.switches = {}, [], []
    self.together = defaultdict(Counter)  # (road class, cruise, LFA, position on a path) -> HDA -> samples
    self.off_anyway = Counter()  # 0x4A3 and 0x4B4 while all of these are there but HDA is not
    first = None
    for event in events:
      if event.which() != "can":
        continue
      first = event.logMonoTime if first is None else first
      self.t = (event.logMonoTime - first) / 1e9
      for frame in event.can:
        if frame.src <= 2:
          self.add(frame.address, bytes(frame.dat))

  def set(self, name, value):
    if self.now.get(name) != value:
      if name in self.now:
        self.log.append((self.t, name, self.now[name], value))
        if name == "HDA" and bool(self.now[name]) != bool(value):
          self.switches.append((self.t, bool(value), self.now.get("0x4A3"), self.now.get("0x4B4")))
      self.now[name] = value

  def add(self, addr, dat):
    if addr in CHANGES and dat[CHANGES[addr]:].strip(b"\xff"):
      self.set(f"0x{addr:03X}", dat[CHANGES[addr]:].hex())
      if addr == 0x4A3:
        self.now["道路"] = bits(dat, 0, 3)
    elif addr == 0x4B4 and len(dat) == 8:
      self.set("位置", "有" if bits(dat, 13, 6) else "無")
      self.now["0x4B4"] = dat.hex()
    elif addr == 0x1A0 and len(dat) >= 9:
      self.set("巡航", "有" if bits(dat, 68, 3) in (1, 2) else "無")
    elif addr == 0x1E0 and len(dat) >= 8:
      self.set("LFA", bits(dat, 47, 2))
      self.set("HDA", bits(dat, 30, 2))
      key = (self.now.get("道路"), self.now.get("巡航"), "有" if self.now["LFA"] else "無", self.now.get("位置"))
      self.together[key][self.now["HDA"] != 0] += 1
      if key == (1, "有", "有", "有") and not self.now["HDA"]:
        self.off_anyway[self.now["0x4A3"]] += 1

  def report(self):
    out = []
    for when, on, info, position in self.switches[:4]:
      out.append(f"  第 {when:.1f} 秒 HDA {'亮起' if on else '熄滅'}，前後的變化：")
      out += [f"    {t - when:+.1f}s {name} {old} → {new}" for t, name, old, new in self.log if -BEFORE <= t - when <= AFTER]
      out.append(f"    當時 0x4A3 {info} 0x4B4 {position}")
    return out


def search_changes(segments, read, find=FIND_CHANGES, look=LOOK_CHANGES):
  together, off_anyway, useless = defaultdict(Counter), [], set()
  found = looked = failed = 0
  for platform, name in segments:
    car = name.split("/")[0]
    if car in useless:  # no HDA message of its own in an earlier one
      continue
    if looked >= look or found >= find:
      break
    looked += 1
    try:
      changes = Changes(read(name))
    except Exception as e:
      failed += 1
      print(f"{looked}. 讀不到 {name}：{e!r}"[:200], flush=True)
      if failed >= 5 and failed == looked:
        print("連續讀不到，請確認 C4 有連上網路。")
        break
      continue
    if not changes.together:
      useless.add(car)
    for key, states in changes.together.items():
      together[key].update(states)
    off_anyway += [(n, platform, name, payload) for payload, n in changes.off_anyway.items()]
    if changes.switches:
      found += 1
      print("\n".join([f"★ {looked}. {platform} {name}", *changes.report()]), flush=True)
    elif looked % 10 == 0:
      print(f"看了 {looked} 段", flush=True)
  print(f"\n總結：看了 {looked} 段，{found} 段有亮起或熄滅。各種條件下 HDA 的秒數：")
  for (road, cruise, lfa, position), states in sorted(together.items(), key=lambda x: (-x[1][True], -x[1][False]))[:10]:
    print(f"  道路等級={road} 巡航={cruise} LFA={lfa} 位置={position}：亮 {states[True] / RATE:.0f}，沒亮 {states[False] / RATE:.0f}")
  print("四個條件都有卻沒亮，最久的：")
  for n, platform, name, payload in sorted(off_anyway, reverse=True)[:5]:
    print(f"  {n / RATE:.0f} 秒 {platform} {name} 0x4A3 {payload}")
  return found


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
  os.environ["DISABLE_FILEREADER_CACHE"] = "1"  # it would fill the small /tmp, which openpilot needs too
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
  todo = [s[1:] for s in sorted(segments)]
  (search_changes if sys.argv[1:] == ["when"] else search)(todo, read)


if __name__ == "__main__":
  main()
