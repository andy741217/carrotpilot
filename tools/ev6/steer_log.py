#!/usr/bin/env python3
"""Why the steering let go in the last parkings, out of the logs on the device and short enough for a screenshot. Reads only.

Run with the car standing:  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/steer_log.py [how many]
With --file the frames of the steering go into a small file, that the phone gets at http://<device ip>:8098 (no position, no camera, no sound)"""
import glob
import http.server
import io
import json
import os
import sys
import zipfile

import zstandard

from openpilot.cereal import log

ROOT = "/data/media/0/realdata"
MARK = b"steer test:"
WHEEL, STEERING, SPAS1, LIMIT = 0x125, 0xEA, 0x165, 600
PORT, LOGS, RUNS = 8098, 90, 12


def raw(path):
  """What can be read: the log that is being written ends in the middle of a block"""
  parts = []
  try:
    with open(path, "rb") as f, zstandard.ZstdDecompressor().stream_reader(f, read_across_frames=True) as reader:
      while part := reader.read(1 << 20):
        parts.append(part)
  except (zstandard.ZstdError, OSError):
    pass
  return b"".join(parts)


def events(data):
  try:
    yield from log.Event.read_multiple_bytes(data, traversal_limit_in_words=2**62)
  except Exception:  # cut off at the end
    pass


def read(data):
  """Time and content of what the steering is about: {name: [(s, ...)]}"""
  seen = {"answer": [], "wheel": [], "stock": [], "ours": [], "host": [], "refused": [], "car": [], "end": []}
  for event in events(data):
    t = event.logMonoTime * 1e-9
    try:
      kind = event.which()
    except Exception:
      continue
    if kind in ("can", "sendcan"):
      for frame in getattr(event, kind):
        if frame.address not in (WHEEL, STEERING, SPAS1):
          continue
        d, src = bytes(frame.dat), frame.src
        if kind == "sendcan":
          if frame.address == SPAS1 and len(d) == 24 and d[11]:
            seen["host"].append((t, d[11] >> 2 & 7, int.from_bytes(d[12:14], "little", signed=True) / 10))
        elif frame.address == SPAS1 and len(d) == 24:
          name = {0: "stock", 128: "ours", 192: "refused"}.get(src)
          if name is not None and (name == "stock" or d[11] >> 2 & 7 in (4, 5)):
            seen[name].append((t, d[11] >> 2 & 7, int.from_bytes(d[12:14], "little", signed=True) / 10))
        elif src == 0 and frame.address == STEERING and len(d) == 24:
          seen["answer"].append((t, d[5] >> 1 & 3, (int.from_bytes(d[10:12], "little") & 0x1FFF) - 4095, d))
        elif src == 0 and frame.address == WHEEL and len(d) == 16:
          seen["wheel"].append((t, int.from_bytes(d[3:5], "little", signed=True) / 10))
    elif kind == "carState":
      c = event.carState
      seen["car"].append((t, str(c.gearShifter), c.vEgo * 3.6, c.brakePressed))
    elif kind == "logMessage" and MARK.decode() in event.logMessage:
      text = event.logMessage
      try:
        text = json.loads(text)["msg"]
      except (ValueError, KeyError, TypeError):
        pass
      seen["end"].append((t, str(text).split(MARK.decode(), 1)[1].strip()))
  return seen


def before(rows, t):
  return next((r for r in reversed(rows) if r[0] <= t), None)


def peaks(answer, start, end):
  """Each time that the torque was above the limit of the panda: (s, ms, peak)"""
  found, run = [], None
  for t, _, torque, _ in (r for r in answer if start <= r[0] <= end):
    if abs(torque) >= LIMIT:
      run = (run[0], t, max(run[2], torque, key=abs)) if run else (t, t, torque)
    elif run:
      found.append(run)
      run = None
  return [(a, (b - a) * 1000 + 10, top) for a, b, top in found + ([run] if run else [])]


def report(seen, end):
  """The lines for one parking, that came to its end at `end`"""
  first = next((r[0] for r in reversed(seen["host"]) if r[0] < end - 40), end - 40)
  host = [r for r in seen["host"] if first < r[0] <= end + 0.1]
  for i in range(len(host) - 1, 0, -1):  # 1 s without a frame is another parking
    if host[i][0] - host[i - 1][0] > 1.0:
      host = host[i:]
      break
  if not host:
    return ["no frames of ours here"]
  start = host[0][0]
  lines = []
  answer = [r for r in seen["answer"] if start - 0.1 <= r[0] <= end + 0.1]
  agreed = None
  count = 0
  for last, now in zip(answer, answer[1:], strict=False):
    if last[1] != 2 and now[1] == 2:
      agreed = now[0]
    elif last[1] == 2 and now[1] != 2:
      count += 1
      t = now[0]
      if count > 4:
        continue
      since = agreed if agreed is not None else start
      ours = [r for r in seen["ours"] if since - 0.1 <= r[0] <= t]
      gaps = [(b[0] - a[0]) * 1000 for a, b in zip(ours, ours[1:], strict=False)]
      sent = [r for r in host if since - 0.1 <= r[0] <= t]
      waits = [(b[0] - a[0]) * 1000 for a, b in zip(sent, sent[1:], strict=False)]
      wheel, car, stock = before(seen["wheel"], t), before(seen["car"], t), before(seen["stock"], t)
      refused = sum(since - 0.1 <= r[0] <= t for r in seen["refused"])
      lines.append(f"#{count} +{t - start:.2f}s held {(t - since) * 1000:.0f}ms answer {last[1]}>{now[1]} gear {car and car[1]} "
                   f"{car[2] if car else 0:.1f}km/h brake {int(car[3]) if car else '?'} stock {stock and stock[1]}")
      lines.append(f"  C4 last {(t - sent[-1][0]) * 1000:.0f}ms gap {max(waits, default=0):.0f} | panda last {(t - ours[-1][0]) * 1000:.0f}ms "
                   f"gap {max(gaps, default=0):.0f} n{len(ours)} no{refused}" if sent and ours else f"  C4 {len(sent)} panda {len(ours)} no{refused}")
      lines.append(f"  wheel {wheel[1] if wheel else '?'} asked {sent[-1][2] if sent else '?'} sent {ours[-1][1:] if ours else '-'}")
      lines.append("  torque " + " ".join(str(r[2]) for r in [r for r in answer if r[0] <= t + 0.03][-12:]))
      lines.append("  EA " + " ".join(f"{i}:{a:02x}>{b:02x}" for i, (a, b) in enumerate(zip(last[3], now[3], strict=True)) if a != b and i > 2))
  over = peaks(answer, start, end + 0.1)
  lines.append(f"let go {count}x, torque over {LIMIT}: " + (" ".join(f"+{a - start:.2f}s {ms:.0f}ms {top}" for a, ms, top in over[:8]) or "never"))
  return lines


def frames(data):
  """One line for each frame of the steering around the parkings of one log: ms, where (c seen, s from the C4), bus, address, content"""
  lines, ends = [], []
  for event in events(data):
    try:
      kind = event.which()
    except Exception:
      continue
    t = event.logMonoTime * 1e-9
    if kind in ("can", "sendcan"):
      lines += [(t, f"{kind[0]} {f.src} {f.address:x} {bytes(f.dat).hex()}") for f in getattr(event, kind) if f.address in (WHEEL, STEERING, SPAS1)]
    elif kind == "carState":
      c = event.carState
      lines.append((t, f"car {c.gearShifter} {c.vEgo:.2f} {int(c.brakePressed)} {int(c.standstill)}"))
    elif kind == "logMessage" and MARK.decode() in event.logMessage:
      text = event.logMessage.split(MARK.decode(), 1)[1].split('"')[0]
      took = float(text.split("'time': ")[1].split(",")[0]) if "'time': " in text else 20.0
      ends.append((t - took - 3.0, t + 1.0))
      lines.append((t, f"end {text}"))
  return [f"{t * 1000:.1f} {text}" for t, text in lines if any(a <= t <= b for a, b in ends)], len(ends)


def pack(paths):
  out, runs = io.BytesIO(), 0
  with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    for i, path in enumerate(paths):
      print(f"\r{i + 1}/{len(paths)} logs, {runs} parkings", end="", flush=True)
      data = raw(path)
      if MARK not in data:
        continue
      lines, count = frames(data)
      if count:
        z.writestr(f"{i:02d}.txt", "\n".join(lines))
      runs += count
      if runs >= RUNS:
        break
  print()
  return out.getvalue(), runs


def serve(content):
  class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
      self.send_response(200)
      self.send_header("Content-Type", "application/zip")
      self.send_header("Content-Disposition", 'attachment; filename="steer-log.zip"')
      self.send_header("Content-Length", str(len(content)))
      self.end_headers()
      self.wfile.write(content)

    def log_message(self, *args):
      print("sent to the phone")

  http.server.HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


def main():
  if "--file" in sys.argv:
    paths = sorted(glob.glob(os.path.join(ROOT, "*", "rlog*")), key=os.path.getmtime, reverse=True)
    content, runs = pack(paths[:LOGS])
    print(f"{runs} parkings, {len(content) // 1024} KB. Open http://<C4>:{PORT} on the phone, Ctrl+C when it is done")
    try:
      serve(content)
    except KeyboardInterrupt:
      print()
    return
  many = int(sys.argv[1]) if len(sys.argv) > 1 else 2
  paths = sorted(glob.glob(os.path.join(ROOT, "*", "rlog*")), key=os.path.getmtime, reverse=True)
  found = 0
  for path in paths[:40]:
    data = raw(path)
    if MARK not in data:
      continue
    seen = read(data)
    for end, text in reversed(seen["end"]):
      why = text.split("'why': ", 1)[-1].split(", 'phase'")[0]
      print(f"== {os.path.basename(os.path.dirname(path))[-14:]} {why}")
      print("\n".join(report(seen, end)))
      found += 1
      if found >= many:
        return
  if not found:
    print(f"no parking in the last {min(len(paths), 40)} logs")


if __name__ == "__main__":
  main()
