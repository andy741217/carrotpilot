"""Passive EV6 CAN capture. Candidate values are for analysis only."""
import csv
import os
import shutil
import signal
import time
from pathlib import Path

ROOT = Path("/data/ev6_radar")
LIMIT = 512 * 1024**2
RESERVE = 3 * 1024**3
HEADER = ("mono_ns", "bus", "id", "hex", "raw64_11", "hypothesis_m", "acc_m", "bcw_left", "bcw_right")


def decode(bus, addr, data):
  if bus == 1 and (0x241 <= addr <= 0x24f or 0x279 <= addr <= 0x287) and len(data) == 24:
    raw = data[8] | ((data[9] & 7) << 8)
    return raw, raw / 10 if raw != 2047 else "", "", "", ""
  if bus == 2 and addr == 0x1a0 and len(data) == 32:
    raw = data[3] | ((data[4] & 7) << 8)
    return "", "", raw / 10 if raw < 2046 else "", "", ""
  if bus == 0 and addr == 0x1ba and len(data) == 24:
    return "", "", "", data[3] >> 6, data[4] & 3
  return None


def main():
  from openpilot.cereal import messaging

  stopping = False

  def stop(*_):
    nonlocal stopping
    stopping = True

  signal.signal(signal.SIGINT, stop)
  signal.signal(signal.SIGTERM, stop)
  os.nice(10)
  sock = messaging.sub_sock("can", timeout=500)
  while not stopping:
    try:
      ROOT.mkdir(mode=0o700, exist_ok=True)
      remaining = LIMIT - sum(p.stat().st_size for p in ROOT.glob("ev6_*.csv"))
      if remaining < 1024**2 or shutil.disk_usage(ROOT).free < RESERVE:
        time.sleep(2)
        continue
      path = ROOT / f"ev6_{time.time_ns()}.csv"
      with path.open("x", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(HEADER)
        start = last = time.monotonic()
        while not stopping:
          event = messaging.recv_one(sock)
          if event is not None and event.valid:
            for frame in event.can:
              bus, addr = frame.src, frame.address
              if bus == 1:
                if not (0x241 <= addr <= 0x24f or 0x279 <= addr <= 0x287):
                  continue
              elif (bus, addr) not in ((0, 0x1ba), (2, 0x1a0)):
                continue
              data = frame.dat
              fields = decode(bus, addr, data)
              if fields is not None:
                writer.writerow((event.logMonoTime, bus, hex(addr), data.hex(), *fields))
          now = time.monotonic()
          if now - last >= 1:
            out.flush()
            last = now
            if now - start >= 300 or out.tell() >= remaining or shutil.disk_usage(ROOT).free < RESERVE:
              break
    except OSError as exc:
      print(f"EV6 capture paused: {exc}", flush=True)
      time.sleep(2)


if __name__ == "__main__":
  main()
