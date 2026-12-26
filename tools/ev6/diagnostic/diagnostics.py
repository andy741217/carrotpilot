"""Read-only, one-second summaries from recorded CAN events."""
# ruff: noqa: B007, C408, E501 (kept as on the branch ev6-diagnostic)
import re
from collections import Counter, defaultdict

NAV = {0x380, 0x4A3, 0x4B4, 0x4B5, 0x4B9, 0x4BA, 0x4BE, 0x4BF, 0x93, 0x94, 0x98, 0x99, 0x9A, 0x363}
SOURCES = {2: "drv", 128: "tx"}
FRONT = (("left", 46, 64, 72, -1), ("right", 75, 88, 96, 1))


class Diagnostics:
  def __init__(self):
    self.start = None
    self.rows = defaultdict(Counter)
    self.count = Counter()
    self.last = {}
    self.nav = {}
    self.skipped = 0
    self.firmware = {}
    self.modes = set()
    self.inventory = {}
    self.controls = Counter()

  def params(self, cp, stock):
    # This fork's stock override takes priority over the requested configuration.
    op = getattr(cp, "openpilotLongitudinalControl", None)
    mode = "未知" if op is None else ("OP Long" if op else "Stock Long")
    self.modes.add("原車控制（分支旗標）" if stock else mode)
    for fw in getattr(cp, "carFw", ()):
      raw = bytes(fw.fwVersion)
      key = (str(fw.ecu), int(fw.address), int(getattr(fw, "subAddress", 0)), raw)
      if key in self.firmware:
        continue
      readable = " ".join(x.decode("ascii") for x in re.findall(rb"[ -~]{3,}", raw))
      parts = re.findall(r"(?<![A-Z0-9])[0-9][A-Z0-9]{4}-[A-Z0-9]{5}(?![A-Z0-9])", readable)
      self.firmware[key] = dict(ecu=key[0], address=hex(key[1]), subAddress=key[2], text=readable,
                                partCandidates=sorted(set(parts)), hex=raw.hex())

  def control(self, cc):
    self.controls["samples"] += 1
    self.controls["lateral"] += int(cc.latActive)
    self.controls["longitudinal"] += int(cc.longActive)

  def inventory_report(self):
    items = []
    for (bus, addr), (first, last, prev, count, changes, gaps, longest, backwards) in sorted(self.inventory.items()):
      hz = round((count - 1) * 1e9 / (last - first), 2) if last > first and not backwards else None
      items.append(dict(src=bus, id=f"0x{addr:03X}", frames=count, changes=changes, hz=hz,
                        gaps150ms=gaps, maxGapMs=round(longest / 1e6, 2) if count > 1 else None,
                        outOfOrder=backwards))
    return items


  def add(self, t, frames):
    if self.start is None:
      self.start = t
    sec = (t - self.start) // 1_000_000_000
    row = self.rows[sec]
    row["can"] += len(frames)
    for f in frames:
      src, addr = f.src, f.address
      # Keep only one payload per source/ID even for long drives.
      key = (src, addr)
      data = bytes(f.dat)
      rec = self.inventory.get(key)
      if rec is None:
        self.inventory[key] = [t, t, data, 1, 0, 0, 0, 0]
      else:
        delta = t - rec[1]
        rec[3] += 1
        rec[4] += data != rec[2]
        rec[5] += delta > 150_000_000
        rec[6] = max(rec[6], delta)
        rec[7] += delta < 0
        rec[1], rec[2] = t, data
      if src >= 192:
        self.count["rejected"] += 1
        continue
      if addr in NAV and src in (0, 2):
        key = f"bus{src} / 0x{addr:03X}"
        info = self.nav.setdefault(key, {"frames": 0, "changes": 0, "nonzero": 0})
        info["changes"] += key in self.last and data != self.last[key]
        info["frames"] += 1
        info["nonzero"] += any(data)
        self.last[key] = data
        row["nav_rx"] += 1
      if src == 2 and addr == 0x1E0 and len(f.dat) == 16:
        row["cluster"] += 1
        row["hda"] += f.dat[3] >> 7
        row["lfa"] += bool((f.dat[5] & 128) or (f.dat[6] & 1))
      if src == 2 and addr == 0x1A0 and len(f.dat) >= 9:
        row["scc"] += 1
        row["cruise"] += (f.dat[8] >> 4 & 7) in (1, 2)
      if addr != 0x1EA or src not in SOURCES:
        continue
      name = SOURCES[src]
      if len(f.dat) != 32 or all(x == 255 for x in f.dat):
        self.count[name + "_invalid"] += 1
        continue
      if name in self.last:
        delta = t - self.last[name]
        if delta > 150_000_000:
          self.count[name + "_gaps"] += 1
      self.last[name] = t
      self.count[name] += 1
      row[name] += 1
      raw = int.from_bytes(f.dat, "little")
      row[name + "_hex"] = bytes(f.dat).hex()
      row[name + "_ms"] = (t - self.start) // 1_000_000
      for side, distance, lateral, status, sign in FRONT:
        prefix = name + "_" + side
        d = raw >> distance & 8191
        row[prefix + "_status"] = raw >> status & 7
        row[prefix + "_m"] = d / 10
        row[prefix + "_lat"] = sign * (raw >> lateral & 255) / 10
        if 0 < d < 8191:
          row[prefix + "_hits"] += 1
          self.count[prefix] += 1
      for side, offset in (("rear_left", 160), ("rear_right", 184)):
        row[name + "_" + side] = raw >> offset & 7

  def report(self):
    rows = [dict(second=s, **r) for s, r in sorted(self.rows.items())]
    c = self.count
    active = sum(r["can"] > 0 for r in self.rows.values())
    sides = sum(c["drv_" + side] >= 3 for side, *_ in FRONT)
    if not active or (not c["drv"] and c["drv_invalid"]):
      result = "資料不足或格式不符"
    elif not c["drv"]:
      result = "D · 未收到 bus2 的 0x1EA"
    elif c["drv"] < 20 or (not sides and (c["drv_left"] or c["drv_right"])):
      result = "資料不足或僅零星距離"
    elif sides == 2:
      result = "A · 左右前方皆有距離樣本"
    elif sides:
      result = "B · 僅單側前方有足夠樣本"
    else:
      result = "C · 收到訊息，未見前方距離"
    coverage = {}
    for name in SOURCES.values():
      for side, *_ in FRONT:
        key = name + "_" + side
        coverage[key] = sum(bool(r[key + "_hits"]) for r in self.rows.values())
      coverage[name] = sum(bool(r[name]) for r in self.rows.values())
    for side, *_ in FRONT:
      coverage[side + "_both"] = sum(bool(r["drv_" + side + "_hits"] and r["tx_" + side + "_hits"])
                                     for r in self.rows.values())
    mode = next(iter(self.modes)) if len(self.modes) == 1 else ("混合" if self.modes else "未知")
    return dict(version=2, mode=mode, modes=sorted(self.modes), controls=dict(self.controls),
                firmware=list(self.firmware.values()), inventory=self.inventory_report(), result=result, counts=dict(c), seconds=active, coverage=coverage, navigation=self.nav,
                skipped=self.skipped, timeline=rows)
