#!/usr/bin/env python3
# ruff: noqa: E501, ISC002, RUF002, RUF003 (kept as on the branch ev6-diagnostic)
"""EV6 導航與 HDA 訊息檢查。只讀 rlog 檔案，不連 CAN、不送任何訊息。

手機：停車後開 http://<C4 的 IP>:8100/hda
SSH：cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/diagnostic/nav_check.py 10        （最近 10 段）
"""
import glob
import json
import os
import sys
from collections import Counter, defaultdict

from diagnostics import Diagnostics
from trip import Trip

ROOT = "/data/media/0/realdata"
MAX_SEGMENTS = 15  # of one drive, the last ones
# 位址: (名稱, 內容從第幾個 byte 開始；前面是校驗碼和計數器)
MSGS = {
  0x093: ("NAVI_PROFILE 新款車的，這台沒有是正常的", 3),
  0x094: ("NAVI_PROSHORT", 3),
  0x098: ("NAVI_RAMP 匝道", 3),
  0x099: ("NAVI_SEGMENT 路段", 3),
  0x09A: ("NAVI_STUB 岔路", 3),
  0x363: ("NAVI_POSITION", 3),
  0x380: ("NAVI_STATUS", 3),
  0x4A3: ("HDA_INFO", 0),
  0x4B4: ("NAVI_POSITION 舊版", 0),
  0x4B5: ("NAVI_SEGMENT 路段 舊版另一種", 0),
  0x4B9: ("NAVI_SEGMENT 路段 舊版（bus130 為傳送回報）", 0),
  0x4BA: ("道路曲線（bus130 為傳送回報）", 0),
  0x4BE: ("NAVI_PROFILE 舊版", 0),
  0x4BF: ("NAVI_STUB 舊版", 0),
  0x1E0: ("LFA/HDA 狀態（摘要取 bus2，bus128 為傳送回報）", 3),
}


def bits(dat, start, size):
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


def fields(addr, dat):
  if addr == 0x4A3 and len(dat) >= 8:
    return (f"LinkClass={bits(dat, 0, 3)} Frwinfo={bits(dat, 3, 3)} SpeedLimit={dat[1]} "
            f"Country={bits(dat, 16, 10)} MapSource={bits(dat, 27, 3)}")
  if addr == 0x1E0 and len(dat) >= 8:
    return f"LFA={bits(dat, 47, 2)} HDA={bits(dat, 31, 1)} HDA設定={bits(dat, 24, 3)} LFA設定={bits(dat, 27, 3)}"
  if addr == 0x4B9 and dat != b"\xff" * 8 and len(dat) >= 8:
    return f"道路等級={bits(dat, 24, 3)} 道路型態={bits(dat, 32, 4)} 車道={bits(dat, 36, 4)} 重設={bits(dat, 22, 2) == 2}（等級1+型態1=高速公路）"
  if addr == 0x363 and len(dat) >= 16:
    return f"LinkClass={bits(dat, 64, 3)}"
  if addr == 0x099 and len(dat) >= 16:
    return f"FOW={bits(dat, 96, 4)} LaneCount={bits(dat, 100, 4)}"
  return ""


# Front distance fields from sunnypilot adas_drv_lead_slots: distance != 0 means a car, unambiguous.
FRONT_SLOTS = {"左前": (46, 13), "右前": (75, 13)}
# Rear fields are unverified 3-bit status, not distance. Per sunnypilot's own comment on the front
# status field it replaces (status: 1 or 4 with a car, 0 or 4 empty), 4 is ambiguous either way, so we
# report the raw value distribution instead of collapsing it into one has-a-car percentage.
REAR_SLOTS = {"左後": (160, 3), "右後": (184, 3)}


# presses of the LFA button and the cruise main button: (address, bit) -> name
BUTTONS = {(0x1CF, 23): "方向盤 LFA 鍵", (0x1CF, 19): "巡航主開關鍵", (0x50, 56): "鏡頭轉送的 LFA 鍵 0x50", (0x110, 56): "鏡頭轉送的 LFA 鍵 0x110"}


NEEDED = ("巡航", "LFA", "0x4A3 高速公路", "0x4B9 高速公路")
# FREEWAY_COUNTRIES of hyundaicanfd.py, in its order
COUNTRIES = dict(zip((804, 276, 616, 440, 428, 233, 203, 703, 348, 642, 498, 100, 528, 56, 442, 40, 756, 438, 578, 752, 208, 246, 352, 250, 492,
                      380, 724, 20, 620, 826, 372, 705, 191, 688, 70, 499, 807, 8, 300, 196, 470, 792, 112, 643, 410),
                     ("烏克蘭 德國 波蘭 立陶宛 拉脫維亞 愛沙尼亞 捷克 斯洛伐克 匈牙利 羅馬尼亞 摩爾多瓦 保加利亞 荷蘭 比利時 盧森堡 奧地利 瑞士 列支敦斯登 "
                      "挪威 瑞典 丹麥 芬蘭 冰島 法國 摩納哥 義大利 西班牙 安道爾 葡萄牙 英國 愛爾蘭 斯洛維尼亞 克羅埃西亞 塞爾維亞 波士尼亞 蒙特內哥羅 "
                      "北馬其頓 阿爾巴尼亞 希臘 賽普勒斯 馬爾他 土耳其 白俄羅斯 俄羅斯 韓國").split(), strict=True))
NAVI_INTERCEPT = 1024  # HyundaiSafetyFlags.CANFD_NAVI_INTERCEPT
TRIED = 40  # samples of 0x1E0, 2 s
JUST_CHANGED = 1e9  # ns
CURVE_AGE = 5e9  # ns
KNOWN_BEFORE = 1e9  # ns, of the freeway before cruise came on


class Stats:
  def __init__(self):
    self.held = {}
    self.now = {}  # the three things that HDA needs, as last seen
    self.together = Counter()
    self.trials = defaultdict(Counter)
    self.trial = None
    self.before = None
    self.trial_since = 0
    self.curve = None  # when the last one was sent
    self.freeway_since = None
    self.hda = False
    self.hda_starts = []  # (trial, the one before if it had just changed)
    self.presses = Counter()
    self.seen = Counter()
    self.cruise = Counter()  # SCC_CONTROL of the ADAS ECU itself: bus 2
    self.control = Counter()
    self.top_speed = 0.0
    self.cars = defaultdict(Counter)
    self.rear = defaultdict(Counter)
    self.count = Counter()
    self.payloads = defaultdict(Counter)
    self.buses = Counter()
    self.seconds = 0.0
    self.diagnostics = Diagnostics()
    self.branches = []
    self.stock = None

  def add_file(self, events):
    first = last = None
    for event in events:
      kind = event.which()
      if kind == "initData" and event.initData.gitBranch not in self.branches:
        self.branches.append(event.initData.gitBranch)
      if kind == "carParams":
        self.stock = any(c.safetyParam & NAVI_INTERCEPT for c in event.carParams.safetyConfigs)
        self.diagnostics.params(event.carParams, self.stock)
      if kind == "carState":
        self.top_speed = max(self.top_speed, event.carState.vEgo * 3.6)
        self.control["車速 80 以上"] += event.carState.vEgo * 3.6 > 80
        self.control["carState"] += 1
      elif kind == "carControl":
        self.diagnostics.control(event.carControl)
        self.control["OP 巡航"] += event.carControl.enabled
        self.control["OP 轉向"] += event.carControl.latActive
        self.control["OP 加減速"] += event.carControl.longActive
        self.control["carControl"] += 1
      if kind != "can":
        continue
      t = event.logMonoTime
      self.diagnostics.add(t, event.can)
      first = t if first is None else min(first, t)
      last = t if last is None else max(last, t)
      for frame in event.can:
        self.buses[frame.src] += 1
        if frame.src >= 192:  # Panda rejected frames only count in the bus totals
          continue
        for (address, bit), name in BUTTONS.items():
          if frame.address == address and len(frame.dat) * 8 > bit:
            key = (name, frame.src)
            down = bits(frame.dat, bit, 1)
            self.presses[key] += down and not self.held.get(key, 0)
            self.held[key] = down
            self.seen[key] += 1
        if frame.address == 0x1A0 and frame.src == 2 and len(frame.dat) >= 9:
          self.cruise["總數"] += 1
          self.cruise["主開關"] += bits(frame.dat, 66, 1)
          self.cruise["巡航中"] += bits(frame.dat, 68, 3) in (1, 2)
        if frame.address == 0x1A0 and frame.src == 2 and len(frame.dat) >= 9:
          cruise = bits(frame.dat, 68, 3) in (1, 2)
          if cruise and self.now.get("巡航") is False and self.freeway_since is not None and t - self.freeway_since >= KNOWN_BEFORE:
            self.trials[self.trial]["開巡航"] += 1
            lfa, curve = self.now.get("LFA"), self.curve is not None and t - self.curve < CURVE_AGE
            self.trials[self.trial]["有效"] += bool(lfa and curve)
          self.now["巡航"] = cruise
        elif frame.address == 0x4BA and frame.src == 130 and bytes(frame.dat) != b"\xff" * 8:
          self.curve = t
        elif frame.address == 0x4A3 and frame.src == 130 and len(frame.dat) >= 8:
          self.now["0x4A3 高速公路"] = bits(frame.dat, 0, 3) == 1
          self.now["0x4A3"] = bytes(frame.dat).hex()
          if not self.now["0x4A3 高速公路"]:
            self.freeway_since = None
          elif self.freeway_since is None:
            self.freeway_since = t
        elif frame.address == 0x4B9 and frame.src == 130 and len(frame.dat) >= 8 and frame.dat[4] != 0xFF:
          self.now["0x4B9 高速公路"] = bits(frame.dat, 24, 3) == 1
        elif frame.address == 0x1E0 and frame.src == 2 and len(frame.dat) >= 8:
          self.now["LFA"] = bits(frame.dat, 47, 2) != 0
          self.together["總數"] += 1
          for name in NEEDED:
            self.together[name] += self.now.get(name, False)
          together = all(self.now.get(name) for name in NEEDED)
          self.together["全部同時"] += together
          self.add_trial(t, together, bits(frame.dat, 31, 1) != 0)
        if frame.address == 0x1EA and len(frame.dat) == 32:
          self.cars[frame.src]["總數"] += 1
          for slot, (bit, width) in FRONT_SLOTS.items():
            self.cars[frame.src][slot] += bits(frame.dat, bit, width) != 0
          for slot, (bit, width) in REAR_SLOTS.items():
            self.rear[frame.src][(slot, bits(frame.dat, bit, width))] += 1
        if frame.address in MSGS:
          key = (frame.address, frame.src)
          self.count[key] += 1
          self.payloads[key][bytes(frame.dat)[MSGS[frame.address][1]:]] += 1
    if first is not None:
      self.seconds += (last - first) / 1e9

  def add_trial(self, t, together, hda):
    if self.now.get("0x4A3 高速公路"):
      country = bits(bytes.fromhex(self.now["0x4A3"]), 16, 10)
      trial = COUNTRIES.get(country, str(country))
      if trial != self.trial:
        self.before, self.trial, self.trial_since = self.trial, trial, t
      self.trials[trial]["條件全到"] += bool(together and self.now.get("LFA") and self.curve is not None and t - self.curve < CURVE_AGE)
      self.trials[trial]["HDA"] += hda
      if hda and not self.hda:
        self.hda_starts.append((trial, self.before if t - self.trial_since < JUST_CHANGED else None))
    self.hda = hda

  def report(self):
    out = [f"CAN 時間 {self.seconds:.0f} 秒，各 BUS 訊息數 {dict(sorted(self.buses.items()))}"]
    if self.branches:
      out.insert(0, "分支 " + "、".join(self.branches))
    if self.stock is not None:
      out.append("模式：" + ("原車自己開，C4 只截斷導航" if self.stock else "C4 控車"))
    def share(counter, name, total):
      return f"{name} {100 * counter[name] / max(counter[total], 1):.0f}%"
    out.append(f"最高車速 {self.top_speed:.0f}，" + share(self.control, "車速 80 以上", "carState"))
    out.append("C4：" + "，".join(share(self.control, n, "carControl") for n in ("OP 巡航", "OP 轉向", "OP 加減速")))
    out.append("DRV：" + "，".join(share(self.cruise, n, "總數") for n in ("主開關", "巡航中")))
    out.append("分析條件（依各訊號最近值）：" + "，".join(share(self.together, n, "總數") for n in (*NEEDED, "全部同時")))
    def seconds(n):
      return f"{n * self.seconds / max(self.together['總數'], 1):.0f} 秒"
    if self.trials:
      tried = [name for name in COUNTRIES.values() if self.trials[name]["條件全到"] >= TRIED]
      out.append(f"LFA、巡航、高速公路、曲線都有的時候，試過 {len(tried)}/{len(COUNTRIES)} 國：{'、'.join(tried) or '無'}")
      out.append("    還沒試到：" + ("、".join(name for name in COUNTRIES.values() if name not in tried) or "無"))
      out.append("    開巡航那一刻：" + ("、".join(f"{name} {n['開巡航']} 次（條件都有 {n['有效']} 次）" for name, n in self.trials.items() if n["開巡航"]) or "無"))
      out += [f"    HDA 亮：{name} {seconds(n['HDA'])}" for name, n in self.trials.items() if n["HDA"]]
    out.append("按鍵次數（bus0 車主按的，bus130 傳送回報，bus1 鏡頭送給 DRV 的）")
    out += [f"    {name} bus{src}: {self.presses[name, src]} 次" for name, src in sorted(self.seen)] + [""]
    hda = Counter()
    for payload, n in self.payloads.get((0x1E0, 2), {}).items():
      hda[bits(bytes(3) + payload, 31, 1) != 0] += n
    if hda:
      out.insert(0, f"bus2 HDA 圖示：{'有開' if hda[True] else '沒開'}（{100 * hda[True] / sum(hda.values()):.1f}% 的樣本）")
    else:
      out.insert(0, "bus2 HDA 圖示：看不出來，沒有 bus2 的 0x1E0")
    for trial, before in self.hda_starts[:5]:
      out.insert(1, f"★ HDA 亮起時是{trial}" + (f"（剛換不到 1 秒，也可能是前一個：{before}）" if before else ""))
    if not self.buses:
      return out + ["沒有任何 CAN 資料：請確認是 rlog 而不是 qlog。"]
    out.append("bus128/130 是傳送回報，不代表 ECU 採用。bus192 以上為拒絕紀錄，僅列入 BUS 總數。")
    for addr, (name, skip) in MSGS.items():
      keys = sorted(k for k in self.count if k[0] == addr)
      if not keys:
        out.append(f"0x{addr:03X} {name}: 沒出現")
      for key in keys:
        seen = self.payloads[key]
        state = "有內容" if any(any(p) for p in seen) else "全零"
        hz = self.count[key] / max(self.seconds, 1e-3)
        out.append(f"0x{addr:03X} {name} bus{key[1]}: {self.count[key]} 筆 {hz:.1f}Hz {state}，{len(seen)} 種內容")
        for payload, n in seen.most_common(4):
          text = fields(addr, bytes(skip) + payload)
          out.append(f"    x{n} {payload.hex()} {text}".rstrip())
    out.append("\n0x1EA 前方兩格非零比例，distance != 0 才算有車（左前、右前）")
    for src in sorted(self.cars):
      n = self.cars[src]["總數"]
      out.append(f"    bus{src}: " + " ".join(f"{slot} {100 * self.cars[src][slot] / n:.1f}%" for slot in FRONT_SLOTS))
    out.append("\n0x1EA 後方兩格 status 原始數值分布（0/1/4 意義未必跟前方一樣，不要當成有車的比例看）")
    for src in sorted(self.rear):
      n = sum(c for (slot, _), c in self.rear[src].items() if slot == next(iter(REAR_SLOTS)))
      for slot in REAR_SLOTS:
        dist = {v: c for (s, v), c in self.rear[src].items() if s == slot}
        out.append(f"    bus{src} {slot}: " + " ".join(f"{v}={100 * c / n:.1f}%" for v, c in sorted(dist.items())))
    return out


def drives(root=ROOT):
  """Finished drives, newest first: name -> its rlogs in order."""
  found = defaultdict(list)
  for ext in ("zst", "bz2"):
    for path in glob.glob(f"{root}/*--*/rlog.{ext}"):
      name, _, segment = os.path.basename(os.path.dirname(path)).rpartition("--")
      if segment.isdigit():
        found[name].append((int(segment), path))
  newest = sorted(found, key=lambda name: max(os.path.getmtime(p) for _, p in found[name]), reverse=True)
  return {name: [p for _, p in sorted(found[name])] for name in newest}


def small_logs(full):
  """The small logs of the segments before the last ones: enough for the summary of the drive, without CAN."""
  found = []
  for path in full:
    folder = os.path.dirname(path)
    found.append(next((p for ext in ("zst", "bz2") if os.path.isfile(p := f"{folder}/qlog.{ext}")), None))
  return found


def both(events, trip):
  for event in events:
    try:
      trip.feed(event)
      trip.turn(event)
    except Exception as e:  # one odd message does not end the report
      trip.count["odd"] += 1
      if trip.count["odd"] == 1:
        print("摘要略過一筆", repr(e), flush=True)
    yield event


def pick(args):
  if args and args[0] == "--drive":
    return drives().get(args[1], [])[-MAX_SEGMENTS:]
  if args and not args[0].isdigit():
    return args
  n = int(args[0]) if args else 10
  files = [f for ext in ("zst", "bz2") for f in glob.glob(f"{ROOT}/*/rlog.{ext}")]
  return sorted(files, key=os.path.getmtime)[-n:]


def main():
  if os.path.isdir("/data/openpilot"):
    sys.path.insert(0, "/data/openpilot")
  from openpilot.tools.lib.logreader import LogReader
  files = pick(sys.argv[1:])
  if not files:
    sys.exit("找不到 rlog")
  stats, trip = Stats(), Trip()
  if "--drive" in sys.argv:
    for path in small_logs(drives().get(sys.argv[2], [])[:-MAX_SEGMENTS]):
      trip.begin(False)
      try:
        for _ in both(LogReader(path) if path else (), trip):
          pass
        trip.missing += path is None
      except Exception as e:
        trip.missing += 1
        print("跳過", path, e, flush=True)
  for i, path in enumerate(files):
    try:
      trip.begin(True)
      try:
        stats.add_file(both(LogReader(path), trip))
      finally:
        trip.finish()
      print(f"讀完 {i + 1}/{len(files)}", flush=True)
    except Exception as e:
      stats.diagnostics.skipped += 1
      print("跳過", path, e, flush=True)
  print("\n".join(stats.report()))
  if "--drive" in sys.argv:
    report = stats.diagnostics.report()
    report.update(drive=sys.argv[2], branches=stats.branches, segments=len(files))
    try:
      report["trip"] = trip.report()
    except Exception as e:  # the CAN part is still worth showing
      print("行程摘要失敗", repr(e), flush=True)
    print("EV6_REPORT " + json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
  main()
