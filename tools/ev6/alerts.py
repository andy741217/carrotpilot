#!/usr/bin/env python3
"""List the warnings of the last drives with what was going on at the time.

Run with the car off:  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/alerts.py
The list is also kept in /data/ev6_console/alerts.txt. Prints no position.
"""
import argparse
import json
import os
import re
import sys
import time
from collections import Counter, deque
from pathlib import Path

ROUTINE = ("preLaneChange", "laneChange", "gasPressedOverride", "steerOverride", "lkasEnable", "lkasDisable", "buttonEnable", "buttonCancel",
           "pcmEnable", "pcmDisable", "pedalPressed", "startup", "reverseGear", "resumeRequired", "brakeHold", "wrongGear", "doorOpen", "seatbeltNotLatched",
           "parkBrake", "wrongCarMode", "belowEngageSpeed", "speedLimit", "silent")
# Counted, but without details: they explain themselves
COUNT_ONLY = ("driverDistracted", "driverUnresponsive", "bigModel", "userBookmark", "laneTurn", "fcw")
# Messages that are only sent on demand. They are always missing and mean nothing
ON_DEMAND = ("alertDebug", "lateralManeuverPlan")
FOLDER = Path("/data/ev6_console")


def events(path):
  import zstandard
  from openpilot.cereal import log
  data = path.read_bytes()
  if data[:4] == b"\x28\xb5\x2f\xfd":
    data = zstandard.ZstdDecompressor().stream_reader(data, read_across_frames=True).read()
  try:
    yield from log.Event.read_multiple_bytes(data)
  except Exception:  # the last segment is cut off when the power goes
    return


def short_error(text):
  try:
    entry = json.loads(text)
    message = entry.get("msg", "")
    if isinstance(message, dict):
      message = {k: [x for x in v if x not in ON_DEMAND] if isinstance(v, list) else v for k, v in message.items() if k != "error"}
      message = " ".join(f"{k}={','.join(map(str, v)) if isinstance(v, list) else v}" for k, v in message.items() if v not in ([], None, True))
    trace = str(entry.get("exc_info") or "").strip().splitlines()
    return f"{entry.get('ctx', {}).get('daemon', '?')}: {message}" + (f" <- {trace[-1]}" if trace else "")
  except (ValueError, AttributeError):
    return text


class Watcher:
  def __init__(self, show_all):
    self.show_all = show_all
    self.found, self.open = [], None
    self.stalls = []
    self.speed, self.engaged, self.offset, self.last_type = 0.0, False, None, ""
    self.load, self.temperature, self.stopped, self.active = [], 0, set(), []
    self.errors = deque(maxlen=12)
    self.start, self.version = None, ""

  def new_drive(self):
    self.open, self.offset, self.last_type, self.start = None, None, "", None
    self.errors.clear()

  def clock(self, t):
    return time.strftime("%m/%d %H:%M:%S", time.localtime(t + self.offset)) if self.offset is not None else f"{t:.0f}s"

  def feed(self, e):
    kind, t = e.which(), e.logMonoTime / 1e9
    if kind == "initData":
      self.version = f"{e.initData.gitBranch} {e.initData.gitCommit[:7]}"
    elif kind == "carState":
      self.speed = e.carState.vEgo * 3.6
    elif kind == "clocks" and e.clocks.wallTimeNanos > 1.6e18:
      self.offset = e.clocks.wallTimeNanos / 1e9 - t
    elif kind == "deviceState":
      self.load, self.temperature = list(e.deviceState.cpuUsagePercent), e.deviceState.maxTempC
    elif kind == "managerState":
      self.stopped = {p.name for p in e.managerState.processes if p.shouldBeRunning and not p.running}
    elif kind == "onroadEvents":
      self.active = [str(x.name) for x in e.onroadEvents]
    elif kind in ("errorLogMessage", "logMessage"):
      text = getattr(e, kind)
      if kind == "errorLogMessage" and "deviceState" in text and "commIssue" not in text:
        self.stalls.append(f"[{self.clock(t)}] {short_error(text)}")
      if kind == "errorLogMessage" or "commIssue" in text or "process_not_running" in text:
        self.errors.append((t, short_error(text)))
        if self.open and t - self.open["t"] < 3:
          self.open["errors"].append(short_error(text))
    elif kind == "selfdriveState":
      s = e.selfdriveState
      if self.start is None:
        self.start = t
      if self.open:
        if s.alertType != self.open["type"]:
          self.open["seconds"], self.open = t - self.open["t"], None
        else:
          self.open["seconds"] = t - self.open["t"]
          self.open["dropped"] |= self.open["engaged"] and not s.enabled
          self.open["events"] |= set(self.active)
      if s.alertType and s.alertType != self.last_type and (self.show_all or not s.alertType.startswith(ROUTINE)):
        self.open = {"t": t, "clock": self.clock(t), "minute": (t - self.start) / 60, "version": self.version,
                     "type": s.alertType, "text": f"{s.alertText1} / {s.alertText2}".strip(" /"),
                     "status": str(s.alertStatus), "speed": self.speed, "engaged": s.enabled, "dropped": False, "seconds": 0, "events": set(self.active),
                     "load": self.load, "temperature": self.temperature, "stopped": sorted(self.stopped),
                     "errors": [m for when, m in self.errors if t - when < 3]}
        self.found.append(self.open)
      self.last_type = s.alertType


def tracebacks(folder, limit=3):
  """Last crashes on the console, without repeats."""
  path, found = folder / "console.log", []
  if not path.is_file():
    return []
  lines = path.read_text(errors="replace").splitlines()
  for i, line in enumerate(lines):
    if "Traceback (most recent call last)" in line:
      block = [line]
      for following in lines[i + 1:i + 40]:
        block.append(following)
        if re.match(r"\d\d:\d\d:\d\d [\w.]+(Error|Exception|Interrupt|Exit)\b", following):
          break
      if not found or found[-1][1:] != block[1:]:
        found.append(block)
  return found[-limit:]


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("root", nargs="?")
  parser.add_argument("--segments", type=int, default=60, help="minutes of driving to look at, newest first")
  parser.add_argument("--last", type=int, default=12, help="how many warnings with details")
  parser.add_argument("--all", action="store_true", help="also lane changes, pedals and buttons")
  args = parser.parse_args()
  if args.root is None:
    from openpilot.common.hardware.hw import Paths
    from openpilot.common.params import Params
    if not Params().get_bool("IsOffroad"):
      sys.exit("請先熄火再執行")
    args.root = Paths.log_root()
  os.nice(15)

  def number(folder):
    tail = folder.name.rsplit("--", 1)[-1]
    return int(tail) if tail.isdigit() else 0

  folders = sorted((p for p in Path(args.root).iterdir() if p.is_dir()), key=lambda p: (p.stat().st_mtime, number(p)))[-args.segments:]
  watcher, route, looked = Watcher(args.all), None, 0
  for i, folder in enumerate(folders):
    logs = [p for n in ("qlog.zst", "qlog", "rlog.zst", "rlog") if (p := folder / n).is_file()]
    if not logs:
      continue
    if folder.name.rsplit("--", 1)[0] != route:
      route = folder.name.rsplit("--", 1)[0]
      watcher.new_drive()
    if i % 10 == 9:
      print(f"... {i + 1}/{len(folders)}", file=sys.stderr, flush=True)
    looked += 1
    for e in events(logs[0]):
      watcher.feed(e)

  lines = [f"EV6ALERTS v1 minutes={looked} warnings={len(watcher.found)}"]
  for name, count in Counter(a["type"] for a in watcher.found).most_common():
    lines.append(f"  {count}x {name}")
  detailed = [a for a in watcher.found if args.all or not a["type"].startswith(COUNT_ONLY)]
  version = None
  for a in detailed[-args.last:]:
    if a["version"] != version:
      version = a["version"]
      lines.append(f"== {version}")
    lines.append(f"[{a['clock']}] min {a['minute']:.0f} {a['speed']:.0f}km/h {'OP on' if a['engaged'] else 'OP off'}{' -> dropped' if a['dropped'] else ''} "
                 + f"{a['seconds']:.1f}s {a['status']} {a['type']}")
    lines.append(f"  events: {', '.join(sorted(a['events'] - {'cruiseMismatch'})) or '-'}")
    stopped = f" stopped: {', '.join(a['stopped'])}" if a["stopped"] else ""
    lines.append(f"  cpu {'/'.join(str(round(x)) for x in a['load'])} {a['temperature']:.0f}C{stopped}")
    for message in list(dict.fromkeys(a["errors"]))[:3]:
      lines.append(f"  log: {message[:220]}")
  if watcher.stalls:
    lines += ["deviceState stalls (bridged, no warning):"] + [f"  {line[:230]}" for line in watcher.stalls[-12:]]
  crashes = tracebacks(FOLDER)
  if crashes:
    lines.append("tmux crashes:")
    for block in crashes:
      lines += [f"  {line[:200]}" for line in block[-8:]] + ["  --"]
  text = "\n".join(lines)
  print(text)
  try:
    FOLDER.mkdir(parents=True, exist_ok=True)
    (FOLDER / "alerts.txt").write_text(text + "\n")
  except OSError:
    pass


if __name__ == "__main__":
  main()
