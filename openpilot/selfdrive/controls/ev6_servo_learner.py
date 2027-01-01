#!/usr/bin/env python3
"""Learns the EV6 angle servo's stiffness table from the messages of the running drive. See lib/ev6_servo_learning.py.
The same for the speed into the turns of a route, see navigation/corner_speed.py. Each has its own switch.

Status:           cd /data/openpilot && PYTHONPATH=. python3 openpilot/selfdrive/controls/ev6_servo_learner.py --status
Start over:       the same with --reset
From old drives:  the same with --from-logs, car off. Not needed, saves driving the first minutes again
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

from openpilot.selfdrive.controls.lib import ev6_curve_limit, ev6_servo_learning as learning
from openpilot.selfdrive.navigation import corner_speed

SERVICES = ("carControl", "carState", "carOutput", "vehicleParameters", "controlsState")
CORNER_SERVICES = (*SERVICES, "navInstruction")
PERIOD = 0.1          # s between looks at the queues
MINUTE = 60.0         # s of driving taken in at once
MIN_PIECE = 3.0       # s
WHEELBASE = 2.9       # m
TARGET_LEAD = 0.31    # s, the wanted angle is meant for this much later


class Collector:
  """Turns messages in the order of their time into rows for the learning."""
  def __init__(self):
    self.car = self.control = self.params = None
    self.torque = self.last = 0.0
    self.rows = []

  def feed(self, e):
    kind = e.which()
    if kind == "carState":
      self.car = e.carState
    elif kind == "carOutput":
      self.torque = e.carOutput.actuatorsOutput.torque
    elif kind == "carControl":
      self.control = e.carControl
    elif kind == "vehicleParameters":
      self.params = e.vehicleParameters
    elif kind == "controlsState" and None not in (self.car, self.control, self.params):
      c, cs, t = e.controlsState, self.car, e.logMonoTime / 1e9
      if t - self.last < 0.005:
        return
      self.last = t
      ok = self.control.latActive and not cs.steeringPressed and cs.vEgo > 3.0 and not cs.steerFaultTemporary
      self.rows.append((t, cs.vEgo, cs.steeringAngleDeg - self.params.angleOffsetDeg, self.torque, cs.steeringTorque, self.params.roll,
                        c.desiredCurvature, c.curvature, ok))

  def seconds(self):
    return self.rows[-1][0] - self.rows[0][0] if self.rows else 0.0

  def take(self):
    """Hands-off steering on an even 100 Hz grid, see learning.chunk."""
    rows, self.rows = self.rows, []
    return pieces(np.array(rows, dtype=float))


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


class CornerLearner:
  """Judges each turn of a route and keeps what the next one can learn from it."""
  def __init__(self, memory=None, log=lambda **what: None):
    self.watch, self.memory, self.log = corner_speed.Watch(), memory or corner_speed.Memory(), log
    self.car = self.control = self.params = None
    self.sent = self.last = 0.0

  def feed(self, e):
    kind = e.which()
    t = e.logMonoTime / 1e9
    if kind == "carState":
      self.car = e.carState
    elif kind == "carOutput":
      self.sent = e.carOutput.actuatorsOutput.torqueOutputCan
    elif kind == "carControl":
      self.control = e.carControl
    elif kind == "vehicleParameters":
      self.params = e.vehicleParameters
    elif kind == "navInstruction":
      nav = e.navInstruction
      found = corner_speed.read_entry(nav) if e.valid else None
      side = nav.maneuverModifier.split(" ")[-1]
      if found is not None and side in corner_speed.SIDES:
        self.watch.ask(t, nav.maneuverDistance, side, found[0], found[2], found[3])
    elif kind == "controlsState" and None not in (self.car, self.control, self.params) and t - self.last >= 0.045:
      self.last = t
      c, cs = e.controlsState, self.car
      angle = cs.steeringAngleDeg - self.params.angleOffsetDeg
      behind = -math.degrees((c.desiredCurvature - c.curvature) * WHEELBASE * max(self.params.steerRatio, 0.1))
      turn = self.watch.update(t, angle, angle + behind, self.sent / ev6_curve_limit.turn_torque(cs.vEgo), cs.vEgo, self.control.latActive, cs.steeringPressed)
      if turn is not None:
        kind, name, wanted, driven, hard = turn
        self.memory.load()
        self.memory.learn(kind, name, wanted, driven, hard)
        self.memory.save()
        self.log(kind=kind, wanted=round(wanted * 3.6, 1), driven=round(driven * 3.6, 1), hard=hard, factor=round(self.memory.factor(kind, name), 3))


def write(path, text):
  """Readers see the old or the new file, never half of one."""
  temporary = f"{path}.tmp"
  with open(temporary, "w") as f:
    f.write(text)
  os.replace(temporary, path)


def start_over(params, state_path=None, live_path=None):
  """Forgets what was learned. The last state stays next to it as .old."""
  state_path, live_path = state_path or learning.STATE_FILE, live_path or learning.LIVE_FILE
  if os.path.exists(state_path):
    os.replace(state_path, f"{state_path}.old")
  state = learning.new_state()
  write(state_path, json.dumps(state))
  if os.path.exists(live_path):
    write(live_path, learning.live_text(state))
  Path(corner_speed.FILE).unlink(missing_ok=True)  # the speeds into turns too
  params.put(learning.STATUS_PARAM, "已清除，重新學習 | " + learning.status(state), block=True)
  params.put_bool(learning.RESET_PARAM, False, block=True)


class Learner:
  def __init__(self, mode, put_status, state_path=None, live_path=None):
    self.state_path, self.live_path = state_path or learning.STATE_FILE, live_path or learning.LIVE_FILE
    self.state = learning.load_state(self.state_path)
    self.mode, self.put_status = mode, put_status
    self.collector = Collector()

  def minute(self):
    """True if the table changed."""
    if not learning.add_minute(self.state, self.collector.take(), self.mode):
      return False
    changed = learning.step(self.state)
    write(self.state_path, json.dumps(self.state))
    if changed:
      write(self.live_path, learning.live_text(self.state))
    self.put_status(learning.status(self.state))
    return changed

  def feed(self, messages):
    for e in sorted(messages, key=lambda e: e.logMonoTime):
      self.collector.feed(e)
    return self.collector.seconds() >= MINUTE and self.minute()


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


def log_events(path):
  import zstandard
  from openpilot.cereal import log
  data = path.read_bytes()
  if data[:4] == b"\x28\xb5\x2f\xfd":
    data = zstandard.ZstdDecompressor().stream_reader(data, read_across_frames=True).read()
  yield from log.Event.read_multiple_bytes(data)


def from_logs(root, newest=200):
  """A new state from the drives on the device."""
  state = learning.new_state()
  folders = sorted((p for p in Path(root).iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime)[-newest:]
  for i, folder in enumerate(folders):
    full = next((p for n in ("rlog.zst", "rlog") if (p := folder / n).is_file()), None)
    collector, mode = Collector(), None
    try:
      for e in log_events(full) if full else ():
        if e.which() == "initData":
          mode = next((int(x.value or b"0") for x in e.initData.params.entries if x.key == "Ev6AngleServo"), None)
        elif e.which() in SERVICES:
          collector.feed(e)
      learning.add_minute(state, collector.take(), mode)
    except Exception:  # cut off by a power loss, or a log of another version
      pass
    if i % 10 == 9:
      print(f"... {i + 1}/{len(folders)}  {learning.status(state)}", flush=True)
  learning.step(state)
  return state


def main():
  parser = argparse.ArgumentParser()
  for name in ("--status", "--reset", "--from-logs"):
    parser.add_argument(name, action="store_true")
  args, _ = parser.parse_known_args()
  if args.status:
    print(details(learning.load_state()))
    return

  from openpilot.common.params import Params
  params = Params()
  if args.reset or args.from_logs:
    if not params.get_bool("IsOffroad"):
      sys.exit("請先熄火再執行")
    if args.reset:
      start_over(params)
    else:
      from openpilot.common.hardware.hw import Paths
      state = from_logs(Paths.log_root())
      write(learning.STATE_FILE, json.dumps(state))
      params.put(learning.STATUS_PARAM, learning.status(state), block=True)
    print(details(learning.load_state()))
    return

  from openpilot.cereal import messaging
  from openpilot.common.swaglog import cloudlog
  if params.get_bool(learning.RESET_PARAM):
    start_over(params)
    cloudlog.event("ev6_servo_learner reset")
  # goes on as usual, the manager ends it if this was all there was to do

  os.nice(10)
  learner = corners = None
  if (params.get(learning.PARAM) or 0) > 0:
    learner = Learner(params.get("Ev6AngleServo"), lambda text: params.put(learning.STATUS_PARAM, text))
  if ev6_curve_limit.read_mode(params) == ev6_curve_limit.ALL:
    corners = CornerLearner(log=lambda **what: cloudlog.event("ev6_corner_speed", **what))
  socks = [messaging.sub_sock(s) for s in (CORNER_SERVICES if corners is not None else SERVICES)]
  while True:
    time.sleep(PERIOD)
    messages = [e for sock in socks for e in messaging.drain_sock(sock)]
    if corners is not None:
      try:
        for e in sorted(messages, key=lambda e: e.logMonoTime):
          corners.feed(e)
      except Exception:
        cloudlog.exception("ev6_corner_speed")
        corners = None  # not again in this drive
    try:
      if learner is not None and learner.feed(messages):
        cloudlog.event("ev6_servo_learner", scales=[b["scale"] for b in learner.state["bands"]])
    except Exception:  # learning is optional
      cloudlog.exception("ev6_servo_learner")
      if learner is not None:
        learner.collector = Collector()


if __name__ == "__main__":
  main()
