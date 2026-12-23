#!/usr/bin/env python3
"""Reads new drives while the car is off and updates what the EV6 angle servo has learned. See lib/ev6_servo_learning.py.

Status:      cd /data/openpilot && PYTHONPATH=. python3 openpilot/selfdrive/controls/ev6_servo_learner.py --status
Start over:  the same with --reset
"""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from openpilot.selfdrive.controls.lib import ev6_servo_learning as learning

NEWEST = 200          # minutes of driving looked at the first time
MIN_PIECE = 3.0       # s
IDLE = 60.0           # s between looks for new drives
SETTLE = 30.0         # s, a log that was just written may not be complete
TARGET_LEAD = 0.31    # s, the wanted angle is meant for this much later


def events(path):
  import zstandard
  from openpilot.cereal import log
  data = path.read_bytes()
  if data[:4] == b"\x28\xb5\x2f\xfd":
    data = zstandard.ZstdDecompressor().stream_reader(data, read_across_frames=True).read()
  yield from log.Event.read_multiple_bytes(data)


def has_curves(path):
  """From the small log, to leave most of the big ones alone."""
  active, hits = False, 0
  for e in events(path):
    kind = e.which()
    if kind == "carControl":
      active = e.carControl.latActive
    elif kind == "carState":
      cs = e.carState
      hits += bool(active and 3.5 < cs.vEgo < 24.5 and abs(cs.steeringAngleDeg) > 3.0)
  return hits > 5


def read(path):
  """(pieces, servo setting). Pieces: hands-off steering on an even 100 Hz grid, see learning.chunk."""
  car = control = params = None
  torque, last, mode, out = 0.0, 0.0, None, []
  for e in events(path):
    kind = e.which()
    if kind == "initData":
      for entry in e.initData.params.entries:
        if entry.key == "Ev6AngleServo":
          mode = int(entry.value or b"0")
    elif kind == "carState":
      car = e.carState
    elif kind == "carOutput":
      torque = e.carOutput.actuatorsOutput.torque
    elif kind == "carControl":
      control = e.carControl
    elif kind == "vehicleParameters":
      params = e.vehicleParameters
    elif kind == "controlsState" and None not in (car, control, params):
      c, t = e.controlsState, e.logMonoTime / 1e9
      if t - last < 0.005:
        continue
      last = t
      ok = control.latActive and not car.steeringPressed and car.vEgo > 3.0 and not car.steerFaultTemporary
      out.append((t, car.vEgo, car.steeringAngleDeg - params.angleOffsetDeg, torque, car.steeringTorque, params.roll, c.desiredCurvature, c.curvature, ok))
  return pieces(np.array(out, dtype=float)), mode


def pieces(data):
  if len(data) < 100:
    return []
  good = (data[:, 8] > 0) & np.isfinite(data).all(axis=1) & (np.diff(data[:, 0], prepend=data[0, 0]) < 0.05)
  edges = np.flatnonzero(np.diff(np.r_[0, good.astype(int), 0]))
  result = []
  for a, b in zip(edges[::2], edges[1::2], strict=True):
    s = data[a:b]
    if s[-1, 0] - s[0, 0] < MIN_PIECE:
      continue
    t = np.arange(s[0, 0], s[-1, 0], 0.01)
    v, angle, torque, driver, roll, wanted, actual = (np.interp(t, s[:, 0], s[:, i]) for i in range(1, 8))
    lead = int(TARGET_LEAD * 100)
    earlier = np.r_[np.full(lead, wanted[0]), wanted[:-lead]]
    # the curvature signals share a sign, the angle has the other one
    degrees = -2534 * (1 + 0.00085 * v ** 2)
    result.append(np.column_stack([v, angle, torque, driver, roll, angle + (earlier - actual) * degrees]))
  return result


def save(state, path=None):
  from openpilot.common.utils import atomic_write
  with atomic_write(path or learning.STATE_FILE, overwrite=True) as f:
    json.dump(state, f)


def new_segments(root, state):
  everything = [p for p in Path(root).iterdir() if p.is_dir()]
  done = {p.name for p in everything} & set(state["done"])  # deleted drives need no entry any more
  state["done"] = sorted(done)
  folders = [p for p in everything if p.name not in done]
  ready = [p for p in folders if not (p / "rlog.lock").exists() and time.time() - p.stat().st_mtime > SETTLE  # noqa: TID251
           and any((p / n).is_file() for n in ("rlog.zst", "rlog"))]
  ready.sort(key=lambda p: p.stat().st_mtime)
  state["done"] += [p.name for p in ready[:-NEWEST]]  # oldest first matters, so these are not read later
  return ready[-NEWEST:]


def take_in(folder, state):
  small, full = ([p for n in names if (p := folder / n).is_file()] for names in (("qlog.zst", "qlog"), ("rlog.zst", "rlog")))
  try:
    found, mode = read(full[0]) if full and (not small or has_curves(small[0])) else ([], None)
  except Exception:  # cut off by a power loss, or a log of another version
    found, mode = [], None
  learning.add_minute(state, folder.name, found, mode)


def run_once(root, state, put_status, path=None, pause=0.5):
  segments = new_segments(root, state)
  for i, folder in enumerate(segments):
    take_in(folder, state)
    if i % 5 == 4:
      save(state, path)
      put_status(learning.status(state) + f" (分析中 {i + 1}/{len(segments)})")
    time.sleep(pause)
  if segments:
    learning.step(state)
    save(state, path)
    put_status(learning.status(state))
  return len(segments)


def details(state):
  lines = [learning.status(state)]
  for band, store in zip(learning.BANDS, state["bands"], strict=True):
    scale, problem = learning.estimate(store["chunks"])
    lines.append(f"{band.name}速 {band.low * 3.6:.0f}-{band.high * 3.6:.0f} km/h: 彎道 {sum(c['seconds'] for c in store['chunks']):.0f} 秒 "
                 + f"/ {len(store['chunks'])} 段, 量到 {scale:.2f}, 套用 {store['scale']:.2f}" + (f" ({problem})" if problem else ""))
    for mode, name in ((None, "舊版"), (0, "伺服關"), (1, "到 85"), (2, "到 125")):
      rows = [c for c in store["chunks"] if c["mode"] == mode]
      if rows:
        seconds = sum(c["seconds"] for c in rows)
        error = (sum(c["miss"] ** 2 * c["seconds"] for c in rows) / seconds) ** 0.5
        lines.append(f"  {name}: 彎道角度誤差 {error:.2f} 度 ({seconds:.0f} 秒)")
  return "\n".join(lines)


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--status", action="store_true")
  parser.add_argument("--reset", action="store_true")
  args, _ = parser.parse_known_args()
  if args.status:
    print(details(learning.load_state()))
    return

  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  params = Params()
  if args.reset:
    save(learning.new_state())
    params.put(learning.STATUS_PARAM, "已重設", block=True)
    print("已重設，下次熄火後重新學習")
    return

  os.nice(19)
  time.sleep(1.5 * SETTLE)  # the last minute has to be complete, so that one drive is one batch and one step
  while True:
    try:
      if params.get(learning.PARAM) in (learning.LEARN_ONLY, learning.APPLY):
        state = learning.load_state()
        if run_once(Paths.log_root(), state, lambda text: params.put(learning.STATUS_PARAM, text)):
          cloudlog.event("ev6_servo_learner", scales=[b["scale"] for b in state["bands"]])
    except Exception:  # learning is optional
      cloudlog.exception("ev6_servo_learner")
    time.sleep(IDLE)


if __name__ == "__main__":
  main()
