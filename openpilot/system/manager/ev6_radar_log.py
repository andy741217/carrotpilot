"""EV6 passive logger V2. Only subscribes to can."""
import csv
import gzip
import os
import shutil
import signal
import time
from pathlib import Path

from openpilot.system.manager.ev6_research.decoder import BUS1, HEADER, Events, decode

ROOT = Path("/data/ev6_radar")
LIMIT = 512 * 1024**2
RESERVE = 3 * 1024**3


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
  tracker = Events()
  while not stopping:
    try:
      ROOT.mkdir(mode=0o700, exist_ok=True)
      remaining = LIMIT - sum(p.stat().st_size for p in ROOT.glob("ev6_*") if p.is_file())
      if remaining < 1024**2 or shutil.disk_usage(ROOT).free < RESERVE or (ROOT / 'PAUSE').exists():
        time.sleep(1)
        continue
      path = ROOT / f"ev6_v2_{time.time_ns()}.csv.gz"
      with gzip.open(path, "xt", compresslevel=1, newline="") as out:
        writer = csv.DictWriter(out, fieldnames=HEADER)
        writer.writeheader()
        start = last = time.monotonic()
        while not stopping:
          event = messaging.recv_one(sock)
          if event is not None and event.valid:
            t = event.logMonoTime
            for frame in event.can:
              bus, addr = frame.src, frame.address
              if not (addr in BUS1 if bus == 1 else (bus, addr) in ((0, 0x1ba), (2, 0x1a0))):
                continue
              data = frame.dat
              for row in decode(bus, addr, data):
                row.update(mono_ns=t, bus=bus, id=hex(addr), hex=data.hex(), event=tracker.update(t, addr, row))
                writer.writerow(row)
          now = time.monotonic()
          if now - last >= 1:
            out.flush()
            last = now
            if (now-start >= 300 or path.stat().st_size >= remaining or
                shutil.disk_usage(ROOT).free < RESERVE or (ROOT / 'PAUSE').exists()):
              break
    except OSError as exc:
      print(f"EV6 capture paused: {exc}", flush=True)
      time.sleep(1)


if __name__ == "__main__":
  main()
