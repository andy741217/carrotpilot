#!/usr/bin/env python3
"""Everything on the CAN buses of a drive, sorted, to look things up later: one page to search and four tables for a spreadsheet.

Every ID is in it. With a DBC its signals carry names, without one every byte is described: range, how often it changes, and what it moves with.
Reads saved logs only and sends nothing.

  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/diagnostic/can_export.py --drive 000000df--a1b2c3d4e5 --out /data/media/0/can
  ... can_export.py --raw 0x413 --drive ...        every frame of one ID, as CSV
"""
import argparse
import csv
import io
import json
import os
import sys
import time
import zipfile
from collections import Counter
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TAIWAN = 8 * 3600
MAX_VALUES = 12      # different contents shown of an ID
MAX_CHANGES = 400    # rows of one ID in the table of changes
FLAGS = ("踩煞車", "踩電門", "左方向燈", "右方向燈", "車門開", "安全帶未繫", "手握方向盤出力", "OP 轉向")
NUMBERS = ("車速", "加速度", "方向盤角度", "方向盤轉速", "方向盤手力")
ALIKE = 0.93         # correlation from which on a byte is said to move with something
DBCS = (("hyundai_canfd_generated", "正式", "這個車系的 DBC"),
        ("hyundai_canfd_rear_scan", "自行整理", "我們自己解出的後方雷達"),
        ("hyundai_canfd_generated_carrot", "僅供參考", "別台車（EV4 等）的 DBC，名稱和數值不一定適用這台"))

# (name, what it is about, IDs)
GROUPS = (
  ("方向盤與轉向", "方向機、方向盤角度、轉向指令、停車輔助轉向", {0x50, 0x110, 0xEA, 0x125, 0x12A, 0x165, 0x16A, 0x2AF}),
  ("車速、煞車與車身動態", "輪速、煞車、車身穩定、加速度", {0x4A, 0x60, 0x65, 0xA0, 0x175, 0x3A0, 0x412}),
  ("動力與排檔", "電門、檔位、馬達", {0x35, 0x100, 0x105, 0x10A, 0x130, 0x40, 0x70}),
  ("巡航與輔助駕駛", "ADAS 控制器的巡航、車道輔助、前方車輛狀態", {0x51, 0x160, 0x1A0, 0x1BA, 0x1DA, 0x1E0, 0x1EA, 0x200, 0x2E0, 0x345}),
  ("前鏡頭", "車道線、速限、前方車輛、大燈控制", {0x11A, 0x1B5, 0x1FA, 0x2BA, *range(0x181, 0x185), *range(0x1B6, 0x1BA), 0x1FB, 0x2A2, 0x2A3, 0x2A4, *range(0x2BB, 0x2BF)}),
  ("前雷達", "前方雷達的目標", set(range(0x201, 0x220))),
  ("角雷達與盲點", "左右後方雷達、盲點警示", {0x1E5, 0x36A, *range(0x240, 0x250), 0x251, *range(0x270, 0x290), 0x2A0}),
  ("燈光、車門與按鍵", "方向燈、車門、安全帶、方向盤按鍵、空調", {0x1AA, 0x1CF, 0x3C1, 0x411, 0x413, 0x41C, 0x47F}),
  ("導航、儀表與時間", "導航、HDA 地圖資料、儀表、時鐘", {0x93, 0x94, 0x98, 0x99, 0x9A, 0x363, 0x380, 0x4A3, 0x4B4, 0x4B5, 0x4B9, 0x4BA, 0x4BE, 0x4BF, 0x4D8, 0x4EB, 0x4F0}),
)
UNKNOWN = "沒有定義"
UNKNOWN_KINDS = (("一直在變", "扣掉校驗碼後，超過 2% 的訊息有變化"), ("偶爾才變", "像開關或狀態，最適合拿來找按鍵"), ("這趟沒變過", "內容固定，或這趟沒用到"))


def bus_name(bus):
  if bus >= 192:
    return f"bus{bus} 被拒絕"
  if bus >= 128:
    return f"bus{bus} C4 送到 bus{bus - 128}"
  return {0: "bus0 車身", 1: "bus1 鏡頭與雷達", 2: "bus2 ADAS 控制器"}.get(bus, f"bus{bus}")


class Definitions:
  def __init__(self):
    from opendbc.can.dbc import DBC
    self.books = []
    for name, trust, about in DBCS:
      try:
        book = DBC(name)
      except Exception as e:  # a missing DBC leaves its IDs without names
        print("沒有 DBC", name, repr(e), flush=True)
        continue
      self.books.append((book, trust, about, {(v.address, v.name): v.def_val for v in book.vals}))

  def find(self, address, size):
    """(message, trust, about, texts of its values). The length has to fit: the same ID can mean something else on another bus."""
    for book, trust, about, texts in self.books:
      message = book.addr_to_msg.get(address)
      if message is not None and message.size == size:
        return message, trust, about, texts
    return None


def sums(a, b):
  """what a correlation needs, so that segments can be added up"""
  return np.stack([np.broadcast_to(x, (a.shape[1], b.shape[1])) for x in
                   (float(len(a)), a.sum(0)[:, None], b.sum(0)[None], (a * a).sum(0)[:, None], (b * b).sum(0)[None], a.T @ b)])


def correlation(s):
  n, x, y, xx, yy, xy = s
  spread = (n * xx - x * x) * (n * yy - y * y)
  with np.errstate(all="ignore"):
    return np.where(spread > 1e-9 * np.maximum(n * xx * n * yy, 1e-30), (n * xy - x * y) / np.sqrt(np.maximum(spread, 1e-30)), 0.0)


class Message:
  """One ID on one bus with one length."""
  def __init__(self, size):
    self.size, self.count, self.first, self.last = size, 0, None, None
    self.low, self.high = np.full(size, 255, np.int64), np.zeros(size, np.int64)
    self.moves = np.zeros(size, np.int64)
    self.mask = np.zeros(size, np.uint8)
    self.steps = self.pairs = self.changed = 0
    self.seconds = 0.0
    self.previous = None
    self.values = Counter()
    self.changes = []
    self.total_changes = 0
    self.kept = None            # last content without check bytes, for the changes
    self.like = {}              # name -> sums
    self.signals = {}           # name -> [low, high, sum, count, Counter or None]
    self.gap = 0.0

  def checks(self):
    """bytes 0 to 2 are the checksum and the counter when byte 2 counts up by one"""
    return 3 if self.size >= 8 and self.pairs and self.steps / self.pairs > 0.8 else 0

  def add(self, t, data, definition, refs):
    """One segment: times and contents as a table of bytes"""
    n = len(t)
    self.first = t[0] if self.first is None else min(self.first, t[0])
    self.last = t[-1] if self.last is None else max(self.last, t[-1])
    self.count += n
    self.seconds += t[-1] - t[0]
    if n > 1:
      self.gap = max(self.gap, float(np.diff(t).max()))
    self.low, self.high = np.minimum(self.low, data.min(0)), np.maximum(self.high, data.max(0))
    if n > 1:
      flips = data[1:] ^ data[:-1]
      self.mask |= np.bitwise_or.reduce(flips, axis=0)
      self.moves += (flips != 0).sum(0)
      self.pairs += n - 1
      if self.size > 2:
        self.steps += int(((data[1:, 2].astype(int) - data[:-1, 2]) % 256 == 1).sum())
    skip = self.checks()
    body = data[:, skip:]
    # a change between two segments counts too
    different = np.ones(n, bool)
    different[1:] = (body[1:] != body[:-1]).any(1)
    if self.kept is not None and len(self.kept) == body.shape[1]:
      different[0] = bytes(body[0]) != self.kept
    old = self.kept
    for i in np.flatnonzero(different)[:2000]:
      new = bytes(body[i])
      if old is not None and len(old) == len(new):
        self.total_changes += 1
        if len(self.changes) < MAX_CHANGES:
          self.changes.append((float(t[i]), old, new, skip))
      old = new
    self.total_changes += max(0, int(different.sum()) - 2000)
    self.changed += int(different[1:].sum())
    self.kept = bytes(body[-1])
    if len(self.values) < 4000:
      kinds, amount = np.unique(body[:: max(1, n // 2000)], axis=0, return_counts=True)
      for k, a in zip(kinds[:1000], amount[:1000], strict=True):
        self.values[bytes(k)] += int(a) * max(1, n // 2000)
    if definition is not None:
      self.decode(data, definition[0])
    if refs is not None and (definition is None or definition[1] == "僅供參考"):
      self.compare(t, data, skip, refs)

  def decode(self, data, message):
    kinds, amount = np.unique(data, axis=0, return_counts=True)
    rows = [bytearray(k) for k in kinds]
    for s in message.sigs.values():
      if max(s.msb, s.lsb) // 8 >= self.size:
        continue
      raw = [s.get_raw_value(r) for r in rows]
      if s.is_signed:
        raw = [x - (1 << s.size) if x >> (s.size - 1) else x for x in raw]
      v = np.array(raw, float) * s.factor + s.offset
      m = self.signals.setdefault(s.name, [np.inf, -np.inf, 0.0, 0, Counter()])
      m[0], m[1] = min(m[0], v.min()), max(m[1], v.max())
      m[2] += float((v * amount).sum())
      m[3] += int(amount.sum())
      if m[4] is not None:
        for x, a in zip(raw, amount, strict=True):
          m[4][x] += int(a)
        if len(m[4]) > 40:
          m[4] = None

  def compare(self, t, data, skip, refs):
    """Without a definition: what do the bytes, pairs of bytes and bits move with?"""
    times, numbers, flags = refs
    step = max(1, len(t) // 600)
    t, data = t[::step], data[::step]
    inside = (t >= times[0]) & (t <= times[-1])
    if inside.sum() < 20:
      return
    t, data = t[inside], data[inside]
    i = np.minimum(np.searchsorted(times, t), len(times) - 1)
    d = data.astype(float)
    words = d[:, :-1] + 256 * d[:, 1:] if self.size > 1 else d[:, :0]
    signed = np.where(words >= 32768, words - 65536, words)
    for name, x in (("byte", d), ("word", words), ("signed", signed)):
      self.like[name] = self.like.get(name, 0) + sums(x, numbers[i])
    self.like["bit"] = self.like.get("bit", 0) + sums(np.unpackbits(data, axis=1, bitorder="little").astype(float), flags[i])

  def hints(self):
    """[(where, what, correlation)], the best place of every quantity"""
    out, skip = [], self.checks()
    if "byte" not in self.like:
      return out
    for j, name in enumerate(NUMBERS):
      best = None
      for kind in ("signed", "word", "byte"):
        r = correlation(self.like[kind])
        r[:skip] = 0
        k = int(np.abs(r[:, j]).argmax()) if len(r) else 0
        if len(r) and abs(r[k, j]) >= ALIKE and (best is None or abs(r[k, j]) > abs(best[2]) + 0.002):
          best = (f"byte {k}" if kind == "byte" else f"byte {k}～{k + 1}（低位在前{'，有正負' if kind == 'signed' else ''}）", name, float(r[k, j]))
      if best:
        out.append(best)
    r = correlation(self.like["bit"])
    r[:8 * skip] = 0
    for j, name in enumerate(FLAGS):
      for k in np.argsort(-np.abs(r[:, j]))[:3]:
        if abs(r[k, j]) >= ALIKE:
          out.append((f"byte {k // 8} 的 bit {k % 8}", name, float(r[k, j])))
    return out


class Catalog:
  def __init__(self):
    self.definitions = Definitions()
    self.messages = {}
    self.clock = self.start = None
    self.segments = 0
    self.versions = []

  def add_segment(self, events):
    times, blocks = {}, {}
    refs, lat = [], False
    for e in events:
      kind = e.which()
      if kind == "can":
        t = e.logMonoTime / 1e9
        for f in e.can:
          dat = f.dat
          key = (f.src, f.address, len(dat))
          block = blocks.get(key)
          if block is None:
            block, times[key] = blocks.setdefault(key, bytearray()), []
          block += dat
          times[key].append(t)
      elif kind == "carState":
        cs = e.carState
        refs.append((e.logMonoTime / 1e9, cs.vEgo, cs.aEgo, cs.steeringAngleDeg, cs.steeringRateDeg, cs.steeringTorque, cs.brakePressed, cs.gasPressed,
                     cs.leftBlinker, cs.rightBlinker, cs.doorOpen, cs.seatbeltUnlatched, cs.steeringPressed, lat))
      elif kind == "carControl":
        lat = e.carControl.latActive
      elif kind == "clocks" and e.clocks.wallTimeNanos > 1.6e18:
        self.clock = e.clocks.wallTimeNanos / 1e9 - e.logMonoTime / 1e9
      elif kind == "initData" and e.initData.gitBranch:
        version = f"{e.initData.gitBranch} {e.initData.gitCommit[:8]}"
        if version not in self.versions:
          self.versions.append(version)
    self.segments += 1
    ref = None
    shift = self.clock or 0.0  # the time of day, so that drives can be put together
    if len(refs) > 50:
      r = np.array(refs, float)
      r[:, 0] += shift
      r = r[r[:, 0].argsort()]
      ref = r[:, 0], r[:, 1:1 + len(NUMBERS)], r[:, 1 + len(NUMBERS):]
    for key, block in blocks.items():
      bus, address, size = key
      if not size:
        continue
      t = np.array(times[key]) + shift
      data = np.frombuffer(bytes(block), np.uint8).reshape(-1, size)
      order = np.argsort(t, kind="stable")
      message = self.messages.setdefault(key, Message(size))
      message.add(t[order], data[order], self.definitions.find(address, size), ref if bus < 128 else None)
      self.start = t.min() if self.start is None else min(self.start, t.min())

  def when(self, t):
    if t > 1e9:
      return time.strftime("%m/%d %H:%M:%S", time.gmtime(t + TAIWAN)) + f".{int(t % 1 * 10)}"
    return f"{t - self.start:.1f}"

  def report(self):
    items = []
    for (bus, address, size), m in sorted(self.messages.items(), key=lambda x: (x[0][1], x[0][0], x[0][2])):
      found = self.definitions.find(address, size)
      skip = m.checks()
      share = m.changed / m.pairs if m.pairs else 0
      kind = 2 if not m.total_changes else 0 if share > 0.02 else 1
      group = next((name for name, _, ids in GROUPS if address in ids and (found or bus != 0 or address in (0x4B4, 0x380))), None)
      item = {"id": f"0x{address:03X}", "bus": bus, "busName": bus_name(bus), "bytes": size, "frames": m.count,
              "hz": round((m.count - self.segments) / m.seconds, 1) if m.seconds > 1 and m.count > self.segments else None,
              "gap": round(m.gap * 1000), "changes": m.total_changes, "kind": UNKNOWN_KINDS[kind][0], "check": skip,
              "group": group or (UNKNOWN if not found else "其他有名稱的"), "name": found[0].name if found else "",
              "trust": found[1] if found else "沒有定義",
              "values": [[bytes(k).hex(" "), n] for k, n in m.values.most_common(MAX_VALUES)], "kinds": len(m.values),
              "table": [[int(m.low[i]), int(m.high[i]), int(m.moves[i]), f"{m.mask[i]:08b}"] for i in range(size)]}
      if found:
        message, _, _, texts = found
        item["signals"] = []
        for s in message.sigs.values():
          v = m.signals.get(s.name)
          if v is None:
            continue
          text = texts.get((address, s.name), "")
          seen = [] if v[4] is None else sorted(v[4])
          item["signals"].append([s.name, s.start_bit, s.size, "Intel" if s.is_little_endian else "Motorola", s.factor, s.offset,
                                  round(v[0], 4), round(v[1], 4), round(v[2] / max(v[3], 1), 4), seen[:20], text])
      if bus < 128:
        item["hints"] = [[where, what, round(r, 3)] for where, what, r in m.hints()]
      items.append(item)
    groups = [[name, about] for name, about, _ in GROUPS] + [["其他有名稱的", "DBC 有名字，但還沒歸類"], [UNKNOWN, "任何 DBC 都沒有，只能看位元組怎麼變"]]
    return {"versions": self.versions, "start": self.when(self.start) if self.start is not None else None, "segments": self.segments,
            "groups": groups, "kinds": UNKNOWN_KINDS, "sources": [[trust, about] for _, trust, about in DBCS], "items": items}

  def tables(self, report):
    """name -> rows, for a spreadsheet"""
    head = ["分類", "ID", "BUS", "BUS 說明", "名稱", "定義來源"]
    def first(x):
      return [x["group"], x["id"], x["bus"], x["busName"], x["name"], x["trust"]]
    order = {name: i for i, (name, _) in enumerate(report["groups"])}
    items = sorted(report["items"], key=lambda x: (order[x["group"]], x["bus"] >= 128, int(x["id"], 16), x["bus"]))
    messages = [head + ["長度", "筆數", "每秒次數", "最長間隔 ms", "變化次數", "變化情形", "前幾個 byte 是校驗與計數", "可能的意思（推測）", "最常見內容"]]
    signals = [head + ["訊號", "起始 bit", "長度 bit", "位元順序", "倍率", "位移", "最小", "最大", "平均", "出現過的原始值", "數值說明"]]
    bytes_ = [head + ["byte", "最小", "最大", "變化次數", "變過的 bit（7→0）", "變過的 bit 數", "備註"]]
    for x in items:
      hints = "；".join(f"{w} 像{what}（相關 {r}）" for w, what, r in x.get("hints", []))
      messages.append(first(x) + [x["bytes"], x["frames"], x["hz"], x["gap"], x["changes"], x["kind"], x["check"], hints, x["values"][0][0] if x["values"] else ""])
      for s in x.get("signals", []):
        signals.append(first(x) + s[:9] + [" ".join(map(str, s[9])), s[10]])
      for i, (low, high, moves, mask) in enumerate(x["table"]):
        bytes_.append(first(x) + [i, low, high, moves, "b" + mask, mask.count("1"), "校驗或計數" if i < x["check"] else ""])
    changes = [["時間", "分類", "ID", "BUS", "名稱", "變的 byte", "原本", "變成", "整筆（不含校驗與計數）"]]
    for x in items:
      m = self.messages[x["bus"], int(x["id"], 16), x["bytes"]]
      if x["bus"] >= 128 or x["kind"] != "偶爾才變":
        continue
      for t, old, new, skip in m.changes:
        where = [i for i in range(len(new)) if old[i] != new[i]]
        changes.append([self.when(t), x["group"], x["id"], x["bus"], x["name"], " ".join(str(i + skip) for i in where), " ".join(f"{old[i]:02x}" for i in where),
                        " ".join(f"{new[i]:02x}" for i in where), new.hex(" ")])
    return {"1_訊息清單": messages, "2_有名稱的訊號": signals, "3_每個byte": bytes_, "4_偶爾才變的變化紀錄": changes}


def page(report):
  safe = json.dumps(report, ensure_ascii=False).replace("<", r"\u003c")
  return (HERE / "can_export.html").read_text().replace("__CAN__", safe)


def bundle(catalog):
  """(page, zip)"""
  report = catalog.report()
  html = page(report)
  out = io.BytesIO()
  with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr("CAN_查詢.html", html)
    for name, rows in catalog.tables(report).items():
      text = io.StringIO()
      csv.writer(text).writerows(rows)
      z.writestr(name + ".csv", "\ufeff" + text.getvalue())
  return html, out.getvalue()


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--drive")
  parser.add_argument("--out", default="/data/media/0/can")
  parser.add_argument("--raw", type=lambda x: int(x, 16), help="every frame of this ID as CSV")
  parser.add_argument("files", nargs="*")
  a = parser.parse_args()
  if os.path.isdir("/data/openpilot"):
    sys.path.insert(0, "/data/openpilot")
  from nav_check import MAX_SEGMENTS, drives
  from openpilot.tools.lib.logreader import LogReader
  files = a.files
  if not files:
    found = drives()
    files = found.get(a.drive or next(iter(found), ""), [])[-MAX_SEGMENTS:]
  if not files:
    sys.exit("找不到 rlog")
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  if a.raw is not None:
    path = out / f"raw_0x{a.raw:03X}.csv"
    with path.open("w", newline="") as f:
      w = csv.writer(f)
      w.writerow(["秒", "BUS", "長度", "內容"])
      for file in files:
        for e in LogReader(file):
          if e.which() == "can":
            w.writerows([f"{e.logMonoTime / 1e9:.4f}", x.src, len(x.dat), bytes(x.dat).hex(" ")] for x in e.can if x.address == a.raw)
    print("寫好", path, flush=True)
    return
  catalog = Catalog()
  for i, file in enumerate(files):
    try:
      catalog.add_segment(LogReader(file))
      print(f"讀完 {i + 1}/{len(files)}", flush=True)
    except Exception as e:
      print("跳過", file, repr(e), flush=True)
  if not catalog.messages:
    sys.exit("沒有任何 CAN 資料")
  html, zipped = bundle(catalog)
  (out / "CAN.html").write_text(html)
  (out / "CAN.zip").write_bytes(zipped)
  print("CAN_READY", flush=True)


if __name__ == "__main__":
  main()
