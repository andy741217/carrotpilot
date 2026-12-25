#!/usr/bin/env python3
"""EV6 導航與 HDA 訊息檢查。只讀 rlog 檔案，不連 CAN、不送任何訊息。

手機：停車後開 http://<C4 的 IP>:8099/hda
SSH：cd /data/openpilot && python3 -m tools.ev6.nav_check 10        （最近 10 段）
"""
import glob
import os
import sys
from collections import Counter, defaultdict

ROOT = "/data/media/0/realdata"
MAX_SEGMENTS = 15  # of one drive, the last ones
# 位址: (名稱, 內容從第幾個 byte 開始；前面是校驗碼和計數器)
MSGS = {
  0x093: ("NAVI_PROFILE 道路曲線", 3),
  0x094: ("NAVI_PROSHORT", 3),
  0x098: ("NAVI_RAMP 匝道", 3),
  0x099: ("NAVI_SEGMENT 路段", 3),
  0x09A: ("NAVI_STUB 岔路", 3),
  0x363: ("NAVI_POSITION", 3),
  0x380: ("NAVI_STATUS", 3),
  0x4A3: ("HDA_INFO", 0),
  0x4B4: ("NAVI_POSITION 舊版", 0),
  0x4B5: ("NAVI_SEGMENT 路段 舊版另一種", 0),
  0x4B9: ("NAVI_SEGMENT 路段 舊版（bus130 是 C4 送給 DRV 的）", 0),
  0x4BA: ("NAVI_PROSHORT 舊版", 0),
  0x4BE: ("NAVI_PROFILE 舊版", 0),
  0x4BF: ("NAVI_STUB 舊版", 0),
  0x1E0: ("LFA/HDA 狀態（只看 bus2，那是 DRV 原始值；bus128 是 C4 送的）", 3),
}


def bits(dat, start, size):
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


def fields(addr, dat):
  if addr == 0x4A3 and len(dat) >= 8:
    return (f"LinkClass={bits(dat, 0, 3)} Frwinfo={bits(dat, 3, 3)} SpeedLimit={dat[1]} "
            f"Country={bits(dat, 16, 10)} MapSource={bits(dat, 27, 3)}")
  if addr == 0x1E0 and len(dat) >= 8:
    return f"LFA={bits(dat, 47, 2)} HDA={bits(dat, 30, 2)} HDA設定={bits(dat, 24, 3)} LFA設定={bits(dat, 27, 3)}"
  if addr == 0x4B9 and dat != b"\xff" * 8 and len(dat) >= 8:
    return f"道路等級={bits(dat, 24, 3)} 道路型態={bits(dat, 32, 4)} 車道={bits(dat, 36, 4)} 重設={bits(dat, 22, 2) == 2}（等級1+型態1=高速公路）"
  if addr == 0x363 and len(dat) >= 16:
    return f"LinkClass={bits(dat, 64, 3)}"
  if addr == 0x099 and len(dat) >= 16:
    return f"FOW={bits(dat, 96, 4)} LaneCount={bits(dat, 100, 4)}"
  return ""


# 0x1EA 四格車輛的「有車」欄位起始 bit（各 3 bits）
SLOTS = {"左前": 72, "右前": 96, "左後": 160, "右後": 184}


class Stats:
  def __init__(self):
    self.cars = defaultdict(Counter)
    self.count = Counter()
    self.payloads = defaultdict(Counter)
    self.buses = Counter()
    self.seconds = 0.0
    self.branches = []

  def add_file(self, events):
    first = last = None
    for event in events:
      kind = event.which()
      if kind == "initData" and event.initData.gitBranch not in self.branches:
        self.branches.append(event.initData.gitBranch)
      if kind != "can":
        continue
      t = event.logMonoTime
      first = t if first is None else min(first, t)
      last = t if last is None else max(last, t)
      for frame in event.can:
        self.buses[frame.src] += 1
        if frame.address == 0x1EA and len(frame.dat) == 32:
          self.cars[frame.src]["總數"] += 1
          for slot, bit in SLOTS.items():
            self.cars[frame.src][slot] += bits(frame.dat, bit, 3) != 0
        if frame.address in MSGS:
          key = (frame.address, frame.src)
          self.count[key] += 1
          self.payloads[key][bytes(frame.dat)[MSGS[frame.address][1]:]] += 1
    if first is not None:
      self.seconds += (last - first) / 1e9

  def report(self):
    out = [f"CAN 時間 {self.seconds:.0f} 秒，各 BUS 訊息數 {dict(sorted(self.buses.items()))}"]
    if self.branches:
      out.insert(0, "分支 " + "、".join(self.branches))
    hda = Counter()
    for payload, n in self.payloads.get((0x1E0, 2), {}).items():
      hda[bits(bytes(3) + payload, 30, 2) != 0] += n
    if hda:
      out.insert(0, f"DRV 自己的 HDA：{'有開' if hda[True] else '沒開'}（{100 * hda[True] / sum(hda.values()):.1f}% 的時間）")
    else:
      out.insert(0, "DRV 自己的 HDA：看不出來，沒有 bus2 的 0x1E0")
    if not self.buses:
      return out + ["沒有任何 CAN 資料：請確認是 rlog 而不是 qlog。"]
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
    out.append("\n0x1EA 周圍車輛，各格有車的時間比例（bus2 = DRV 自己填的，bus128 = C4 送去儀表板的）")
    for src in sorted(self.cars):
      n = self.cars[src]["總數"]
      out.append(f"    bus{src}: " + " ".join(f"{slot} {100 * self.cars[src][slot] / n:.1f}%" for slot in SLOTS))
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
  stats = Stats()
  for i, path in enumerate(files):
    try:
      stats.add_file(LogReader(path))
      print(f"讀完 {i + 1}/{len(files)}", flush=True)
    except Exception as e:
      print("跳過", path, e, flush=True)
  print("\n".join(stats.report()))


if __name__ == "__main__":
  main()
