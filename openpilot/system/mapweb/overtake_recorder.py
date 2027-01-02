#!/usr/bin/env python3
"""EV6: keeps what overtake_shadow.py says around each time that we signal left or that a slow car holds us up, for /replay on the phone.

It only listens: it has no socket to send with and sets no parameter, so it can't make a lamp, the wheel, the accelerator or the brake do anything. What it
keeps is relative to our car, without the place and without pictures. Files: FOLDER, the newest KEEP of them.
"""
import contextlib
import gzip
import json
import math
import os
import re
import time
from collections import deque
from pathlib import Path

from openpilot.system.mapweb.overtake_shadow import BACK, BLIND, CELL, CLEAR, CLOSE, CONFLICT, LANES, MIN_SPEED, Shadow

FOLDER = Path("/data/ev6_overtake")
KEEP = 40
NAME = re.compile(r"[0-9]{10}\.json\.gz")
EVERY = 0.2              # s
BEFORE, AFTER, LONGEST = 8.0, 6.0, 60.0  # s
SLOW = 12.0              # s of those that begin only because the car ahead is slow
WORST = {CLEAR: 0, BLIND: 1, CLOSE: 2, CONFLICT: 3}
VERSION = 1


def whole(value, digits=1):
  return None if value is None or not math.isfinite(value) else round(value, digits)


def frame(t, v, out, still, signal, hand, brake) -> dict:
  """One step, small. cars: [number, m ahead, m to the left, m/s faster, m/s to the left, length, kind, seen now, sure]"""
  return {"t": round(t, 2), "v": round(v, 1), "moved": round(out["moved"], 2), "signal": signal, "hand": hand, "brake": brake,
          "wanted": out["wanted"], "verdict": out["verdict"], "when": out["when"], "later": out["later"], "blind": out["blind"], "rule": out["rule"],
          "sight": whole(out["sight"], 0), "flow": whole(out["flow"]),
          "who": None if out["who"] is None else [out["who"][0], *(whole(q) for q in out["who"][1:4]), out["who"][4]],
          "cars": [[k.number, round(k.x, 1), round(k.y, 2), round(k.v, 1), round(k.vy, 1), round(2 * k.half, 1), k.kind, int(k.seen), int(k.sure)]
                   for k in out["cars"] if abs(k.x) < 130.0 and abs(k.y) < 15.0],
          "lost": [[round(x, 1), round(y, 1)] for x, y in out["lost"]], "view": ["".join(map(str, row)) for row in out["view"]],
          "still": still}


def summary(event) -> dict:
  """What the list on the phone shows of it"""
  frames = event["frames"]
  lit = next((f for f in frames if f["signal"] and f["t"] >= event["begin"]), None)
  then = [f for f in frames if f["t"] >= event["begin"]]
  worst = max(then, key=lambda f: WORST[f["verdict"]])
  return {"name": event["name"], "time": event["time"], "why": event["why"], "seconds": round(frames[-1]["t"] - frames[0]["t"]),
          "speed": round(frames[0]["v"] * 3.6),
          "worst": worst["verdict"], "at_lamp": lit and lit["verdict"], "rule_at_lamp": lit and lit["rule"], "crossed": max(f["moved"] for f in frames) > 1.5,
          "differs": round(sum((f["verdict"] in (CONFLICT, CLOSE)) != bool(f["rule"]) for f in then) * EVERY)}  # s


class Recorder:
  """Which steps are worth keeping. clock: the time of the day"""
  def __init__(self, folder=FOLDER, clock=lambda: time.time_ns() / 1e9):
    self.folder, self.clock = Path(folder), clock
    self.ring, self.event, self.last, self.told = deque(), None, -math.inf, False

  def begin(self, step, why):
    self.event = {"version": VERSION, "begin": step["t"], "time": int(self.clock()), "why": why, "frames": list(self.ring)}
    self.last = step["t"]

  def take(self, now, step) -> str | None:
    """Returns the name of an event that is complete. One with the lamp is always its own: a slow car ahead before it is only what led to it"""
    self.ring.append(step)
    while now - self.ring[0]["t"] > BEFORE:
      self.ring.popleft()
    fast = step["v"] > MIN_SPEED
    self.told &= step["wanted"]  # the same slow car is told once
    if fast and step["signal"] and (self.event is None or self.event["why"] == "slow"):
      self.begin(step, "signal")
    elif self.event is not None:
      self.event["frames"].append(step)
      if step["signal"]:
        self.last = now
      over = now - self.event["begin"] > SLOW if self.event["why"] == "slow" else now - self.last > AFTER or now - self.event["begin"] > LONGEST
      return self.close() if over else None
    elif fast and step["wanted"] and not self.told:
      self.begin(step, "slow")
    self.told |= self.event is not None and step["wanted"]
    return None

  def close(self) -> str | None:
    """Writes it down"""
    event, self.event = self.event, None
    if event is None:
      return None
    event |= {"name": f"{event['time']:010d}.json.gz", "back": BACK, "cell": CELL, "lanes": LANES}
    event["summary"] = summary(event)
    self.folder.mkdir(parents=True, exist_ok=True)
    new = self.folder / "new"
    new.write_bytes(gzip.compress(json.dumps(event, separators=(",", ":"), allow_nan=False).encode(), 5))
    new.replace(self.folder / event["name"])
    for old in names(self.folder)[KEEP:]:
      with contextlib.suppress(OSError):
        (self.folder / old).unlink()
    return event["name"]


def names(folder=FOLDER) -> list[str]:
  """The newest first"""
  try:
    return sorted((name for name in os.listdir(folder) if NAME.fullmatch(name)), reverse=True)
  except OSError:
    return []


def load(name, folder=FOLDER) -> dict:
  if not NAME.fullmatch(name):
    raise ValueError("name")
  return json.loads(gzip.decompress((Path(folder) / name).read_bytes()))


class Shelf:
  """For the page: the list, without reading every file each time"""
  def __init__(self, folder=FOLDER):
    self.folder, self.known = folder, {}

  def show(self) -> list[dict]:
    there = names(self.folder)
    self.known = {name: q for name, q in self.known.items() if name in there}
    for name in there:
      if name not in self.known:
        try:
          self.known[name] = load(name, self.folder)["summary"]
        except (OSError, ValueError, KeyError, EOFError):  # a file that was cut off
          continue
    return [self.known[name] for name in there if name in self.known]


def lamp(data) -> bool:
  """What card says about the lamps: is the left one in use, whoever switched it on"""
  said = json.loads(bytes(data))
  return "left" in (said.get("on"), said.get("driver"))


def main():
  import openpilot.cereal.messaging as messaging
  from opendbc.car.structs import car
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  os.nice(10)
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  while CP.carFingerprint != "KIA_EV6":
    time.sleep(60)

  socks = {name: messaging.sub_sock(name, conflate=True) for name in ("allAround", "carState", "modelV2", "radarState", "customReservedRawData2")}
  shadow, recorder = Shadow(), Recorder()
  got = {}
  while True:
    time.sleep(EVERY)
    now = time.monotonic()
    try:
      for name, sock in socks.items():
        msg = messaging.recv_one_or_none(sock)
        if msg is not None:
          got[name] = getattr(msg, name), msg.logMonoTime * 1e-9
      step = look(shadow, got, now)
      if step is not None and (name := recorder.take(now, step)):
        cloudlog.warning(f"overtake recorder: {name}")
    except Exception:
      cloudlog.exception("overtake recorder: begins anew")
      shadow, recorder = Shadow(), Recorder()
      time.sleep(5)


def look(shadow, got, now) -> dict | None:
  """got: name -> (message, its time in s). Returns a frame"""
  if "carState" not in got or "allAround" not in got or now - got["carState"][1] > 0.5:
    return None
  CS, (around, t) = got["carState"][0], got["allAround"]
  fresh = {name: q[0] for name, q in got.items() if now - q[1] < 1.0}
  said = lamp(fresh["customReservedRawData2"]) if "customReservedRawData2" in fresh else False
  signal = bool(CS.leftBlinker or said)
  lead = fresh["radarState"].leadOne if "radarState" in fresh else None
  lines = fresh["modelV2"].laneLines if "modelV2" in fresh else ()
  line = -lines[1].y[0] if len(lines) == 4 and len(lines[1].y) else None
  set_speed = CS.vCruise / 3.6 if 0 < CS.vCruise < 255 else 0.0
  out = shadow.step(now, CS.vEgo, CS.steeringAngleDeg, around.vehicles, around.front, around.corner, (lead.dRel, lead.vLead) if lead and lead.present else None,
                    set_speed, signal, line, now - t)
  return frame(now, CS.vEgo, out, list(around.still), signal, bool(CS.steeringPressed), bool(CS.brakePressed))


if __name__ == "__main__":
  main()
