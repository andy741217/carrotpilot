"""EV6 local diagnostic CSVs. No CAN transmission or changes to loggerd."""
import os
import re
import shutil
import time
from collections import deque
from pathlib import Path
from uuid import uuid4

WINDOW = 5_000_000_000
LIMIT = 512 * 1024**2
RESERVE = 2 * 1024**3
ROOT = Path("/data/media/0/reverse_logs")
HEADER = "mono_ns,relative_ms,gear,speed_mps,bus,can_id,dlc,data_hex,valid\n"


class ReverseLogger:
  def __init__(self, root, decode):
    self.root = root
    self.decode = decode
    self.history = deque(maxlen=700)
    self.active = {}
    self.reverse = False
    self.gear = "unknown"
    self.speed = ""
    self.last_state = 0
    self.next_check = 0

  def check_space(self):
    exports = (p for p in self.root.iterdir() if re.fullmatch(r"reverse_\d{8}_\d{6}_[0-9a-f]{8}\.csv", p.name)
               and not p.is_symlink() and p.is_file())
    files = sorted(exports, key=lambda p: p.stat().st_mtime_ns)
    total = sum(p.stat().st_size for p in files)
    for path in files:
      if total < LIMIT:
        break
      if path not in self.active:
        total -= path.stat().st_size
        path.unlink()
    if total >= LIMIT or shutil.disk_usage(self.root).free < RESERVE:
      raise OSError("Reverse CSV storage limit reached")

  def start(self, now):
    self.root.mkdir(parents=True, exist_ok=True)
    self.check_space()
    stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
    path = self.root / f"reverse_{stamp}_{uuid4().hex[:8]}.csv"
    stream = path.open("x", buffering=65536, encoding="ascii")
    self.active[path] = [stream, now, None]
    stream.write(HEADER)
    for ts, gear, speed, raw in self.history:
      if ts >= now - WINDOW:
        self.write(stream, now, ts, gear, speed, self.decode(raw))

  @staticmethod
  def write(stream, start, ts, gear, speed, event):
    prefix = f"{ts},{(ts - start) / 1e6:.3f},{gear},{speed},"
    valid = int(event.valid)
    stream.write("".join(f"{prefix}{f.src},0x{f.address:X},{len(f.dat)},{f.dat.hex()},{valid}\n"
                         for f in event.can if f.src < 128))

  def state(self, ts, gear, speed):
    self.gear, self.speed = gear, speed
    if gear == "unknown":
      return
    self.last_state = ts
    if gear == "reverse" and not self.reverse:
      self.reverse = True
      self.start(ts)
    elif gear != "reverse" and self.reverse:
      self.reverse = False
      for entry in self.active.values():
        if entry[2] is None:
          entry[2] = ts + WINDOW

  def tick(self, ts):
    if ts - self.last_state > 1_000_000_000:
      self.gear, self.speed = "unknown", ""
      if self.reverse:
        self.reverse = False
        for entry in self.active.values():
          if entry[2] is None:
            entry[2] = self.last_state + WINDOW
    for path, (stream, _, end) in list(self.active.items()):
      if end is not None and ts > end:
        del self.active[path]
        stream.close()
    if self.active and ts >= self.next_check:
      self.next_check = ts + 1_000_000_000
      for stream, _, _ in self.active.values():
        stream.flush()
      self.check_space()

  def packet(self, ts, raw):
    self.tick(ts)
    while self.history and self.history[0][0] < ts - WINDOW:
      self.history.popleft()
    self.history.append((ts, self.gear, self.speed, raw))
    if self.active:
      event = self.decode(raw)
      for stream, start, _ in self.active.values():
        self.write(stream, start, ts, self.gear, self.speed, event)

  def close(self):
    while self.active:
      stream = self.active.popitem()[1][0]
      try:
        stream.close()
      except OSError as exc:
        print(f"Reverse CSV close failed: {exc}", flush=True)


def main():
  from openpilot.cereal import messaging

  os.nice(10)
  can = messaging.sub_sock("can", timeout=100)
  state = messaging.sub_sock("carState")
  logger = ReverseLogger(ROOT, messaging.log_from_bytes)
  try:
    while True:
      raw = messaging.drain_sock_raw(can, wait_for_one=True)
      events = [(e.logMonoTime, 0, e) for e in messaging.drain_sock(state) if e.valid]
      events.extend((messaging.log_from_bytes(data).logMonoTime, 1, data) for data in raw)
      try:
        for ts, kind, data in sorted(events, key=lambda row: row[:2]):
          if kind:
            logger.packet(ts, data)
          else:
            cs = data.carState
            logger.state(ts, str(cs.gearShifter), round(cs.vEgo, 3))
        logger.tick(time.monotonic_ns())
      except OSError as exc:
        logger.close()
        print(f"Reverse CSV unavailable: {exc}", flush=True)
  finally:
    logger.close()
