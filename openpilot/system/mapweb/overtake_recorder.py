#!/usr/bin/env python3
"""EV6: keeps what is around us at the moments that are worth a second look, for /replay on the phone: with what overtake_shadow.py says each time that we
signal left or that a slow car holds us up, and at any speed when openpilot brakes hard, somebody cuts in or comes across, a scooter passes us, one that
the radars had lost is there again, or openpilot slows down for a car that the list does not have (Watch).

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

from openpilot.selfdrive.car.moving import turn_rate
from openpilot.system.mapweb.shadow_log import Daily, GROUP, Options, trim
from openpilot.system.mapweb.surround import Moments, Surround
from openpilot.system.mapweb.overtake_shadow import BACK, BLIND, CELL, CLEAR, CLOSE, CONFLICT, LANES, MIN_SPEED, Shadow

FOLDER = Path("/data/ev6_overtake")
KEEP = 40                # of each of the two
NAME = re.compile(r"[0-9]{10}(-t)?\.json\.gz")  # -t: not about overtaking
EVERY = 0.2              # s
BEFORE, AFTER, LONGEST = 8.0, 6.0, 60.0  # s
SLOW = 12.0              # s of those that begin only because the car ahead is slow
WORST = {CLEAR: 0, BLIND: 1, CLOSE: 2, CONFLICT: 3}
VERSION = 3
HARD = -1.8              # m/s^2 that openpilot asks for
FOR_NOBODY = -0.5, 1.0   # the same, and s for which it follows a car that is not in the list
OVER, INSIDE, SLIDE = 2.2, 1.4, 0.3  # m from the middle of our lane, to come in from and to be in, and m/s to the side
NEAR = 35.0              # m ahead for that
ACROSS, MEETS, CROSS_NEAR = 2.5, 3.0, 25.0  # m/s to the side, s until it is ahead of us, m ahead
BENDS = 1 / 60           # 1/m: where we turn ourselves, everybody seems to come in
PASSES = -6.0, 2.0       # m: known behind this, and then ahead of that
AGAIN = 10.0             # s until the same is told again
FOLLOWED = 4.0, 1.8      # m along and to the side: the car ahead is this one of the list


def whole(value, digits=1):
  return None if value is None or not math.isfinite(value) else round(value, digits)


def frame(t, v, out, still, signal, hand, brake, more=None) -> dict:
  """One step, small. cars: [number, m ahead, m to the left, m/s faster, m/s to the left, length, kind, who sees it, sure, s since it was seen]"""
  return {"t": round(t, 2), "v": round(v, 1), "moved": round(out["moved"], 2), "signal": signal, "hand": hand, "brake": brake,
          "wanted": out["wanted"], "verdict": out["verdict"], "when": out["when"], "later": out["later"], "blind": out["blind"], "rule": out["rule"],
          "sight": whole(out["sight"], 0), "flow": whole(out["flow"]),
          "who": None if out["who"] is None else [out["who"][0], *(whole(q) for q in out["who"][1:4]), out["who"][4]],
          "cars": [[k.number, round(k.x, 1), round(k.y, 2), round(k.v, 1), round(k.vy, 1), round(2 * k.half, 1), k.kind, k.sources, int(k.sure),
                    round(k.last, 1)]
                   for k in out["cars"] if abs(k.x) < 130.0 and abs(k.y) < 15.0],
          "lost": [[round(x, 1), round(y, 1), round(v, 1)] for x, y, v in out["lost"]], "view": ["".join(map(str, row)) for row in out["view"]],
          "still": still, "back": out["back"], **(more or {})}


class Watch:
  """What else is worth a second look. Each of them once: (why, number or None)"""
  def __init__(self):
    self.moments = Moments()
    self.near_line = None
    self.sides, self.told, self.hard, self.nobody = {}, {}, False, None  # nobody: since when openpilot follows a car that the list does not have

  def look(self, t, step, cars=()) -> list[tuple[str, int | None]]:
    """cars: of overtake_shadow.py, those of the same step"""
    v, out, here = step["v"], [], {}
    if step.get("near_line"):
      if self.near_line is None:
        self.near_line = t
      if t - self.near_line >= 0.6:
        out.append(("lane", None))
    else:
      self.near_line = None
    if step.get("eight"):
      out += self.moments.look(t, v, cars, step["eight"], step.get("bend", 0.0), step["signal"] or step["moved"] > 0.3)
    bend = abs(step.get("bend", 0.0))
    hard = bool(step.get("op")) and step.get("want", 0.0) < HARD and not step["brake"] and v > 3.0
    if hard and not self.hard:
      out.append(("brake", step["lead"][3] if step.get("lead") else None))
    self.hard = hard
    alone = bool(step.get("op") and step.get("lead")) and step["lead"][3] is None and v > 3.0
    self.nobody = None if not alone else t if self.nobody is None else self.nobody
    if alone and t - self.nobody >= FOR_NOBODY[1] and step["want"] < FOR_NOBODY[0] and not step["brake"]:
      out.append(("nobody", None))
    for number, x, y, faster, over, length, kind, _, sure, _ in step["cars"]:
      if not sure:
        continue
      came, behind = self.sides.get(number, (-math.inf, False))  # when it was beside our lane, and was it behind us
      if OVER < abs(y) < 6.0:
        came = t
      behind |= x < PASSES[0]
      moves = math.hypot(v + faster, over) > 2.0
      if (moves and bend < BENDS and v > 20 / 3.6 and not step["signal"] and step["moved"] < 0.3 and abs(y) < INSIDE and t - came < 2.5 and
          0.0 < x - length / 2 < NEAR and SLIDE < abs(over) < v + faster):
        out.append(("cut in", number))
      if abs(over) > max(ACROSS, abs(v + faster)) and 0.0 < x < CROSS_NEAR and bend < BENDS and v < MIN_SPEED and 0.0 < -y / over < MEETS:
        out.append(("across", number))
      if kind == 3 and behind and x > PASSES[1] and moves and abs(y) < 6.0:
        out.append(("scooter", number))
      if number == step["back"] and moves and abs(x) < CROSS_NEAR and abs(y) < 6.0:
        out.append(("lost", number))
      here[number] = came, behind
    self.sides = here
    self.told = {key: q for key, q in self.told.items() if t - q < AGAIN}
    new = [key for key in out if key not in self.told]
    self.told |= dict.fromkeys(out, t)
    return new


def summary(event) -> dict:
  """What the list on the phone shows of it"""
  frames = event["frames"]
  lit = next((f for f in frames if f["signal"] and f["t"] >= event["begin"]), None)
  then = [f for f in frames if f["t"] >= event["begin"]]
  town = event["why"] not in ("signal", "slow")
  worst = max(then, key=lambda f: WORST[f["verdict"]])
  return {"name": event["name"], "time": event["time"], "why": event["why"], "commit": event["commit"], "town": town,
          "marks": list(dict.fromkeys(q[1] for q in event["marks"])), "seconds": round(frames[-1]["t"] - frames[0]["t"]),
          "speed": round(frames[0]["v"] * 3.6),
          "worst": None if town else worst["verdict"], "at_lamp": lit and lit["verdict"], "rule_at_lamp": lit and lit["rule"],
          "crossed": max(f["moved"] for f in frames) > 1.5,
          "differs": round(sum((f["verdict"] in (CONFLICT, CLOSE)) != bool(f["rule"]) for f in then) * EVERY)}  # s


class Recorder:
  """Which steps are worth keeping. clock: the time of the day"""
  def __init__(self, folder=FOLDER, clock=lambda: time.time_ns() / 1e9, commit="", options=None):
    self.folder, self.clock, self.commit = Path(folder), clock, commit[:10]
    self.watch = Watch()
    self.options = options or Options()
    self.daily = Daily(self.folder) if self.options.daily else None
    self.previous_signal = self.previous_wanted = False
    self.ring, self.event, self.last, self.told = deque(), None, -math.inf, False

  def begin(self, step, why):
    self.event = {"version": VERSION, "begin": step["t"], "time": int(self.clock()), "why": why, "commit": self.commit, "marks": [], "frames": list(self.ring)}
    self.last = step["t"]

  def take(self, now, step, cars=()) -> str | None:
    """Returns the name of an event that is complete. One with the lamp is always its own: a slow car ahead before it is only what led to it"""
    fast = "Pass" in self.options.groups and step["v"] > MIN_SPEED
    marks = [[round(step["t"], 2), *q] for q in self.watch.look(now, step, cars) if GROUP.get(q[0]) in self.options.groups]
    if self.daily is not None:
      triggers = [q[1] for q in marks]
      signal, wanted = fast and step["signal"], fast and step["wanted"]
      if signal and not self.previous_signal:
        triggers.append("signal")
      elif wanted and not self.previous_wanted and not signal:
        triggers.append("slow")
      self.previous_signal, self.previous_wanted = signal, wanted
      with contextlib.suppress(OSError):
        self.daily.count(self.clock(), triggers)
    if not self.options.clips:
      return None
    self.ring.append(step)
    while now - self.ring[0]["t"] > BEFORE:
      self.ring.popleft()
    self.told &= step["wanted"]  # the same slow car is told once
    if fast and step["signal"] and (self.event is None or self.event["why"] == "slow"):
      self.begin(step, "signal")
    elif self.event is not None:
      self.event["frames"].append(step)
      if marks and self.event["why"] == "slow":
        self.event["why"] = marks[0][1]
        self.event["begin"] = step["t"]
      if marks or (step["signal"] and fast):
        self.last = now
      self.event["marks"] += marks
      over = now - self.event["begin"] > SLOW if self.event["why"] == "slow" else now - self.last > AFTER or now - self.event["begin"] > LONGEST
      return self.close() if over else None
    elif marks:
      self.begin(step, marks[0][1])
    elif fast and step["wanted"] and not self.told:
      self.begin(step, "slow")
    if self.event is not None and not self.event["marks"]:
      self.event["marks"] = marks
    self.told |= self.event is not None and step["wanted"]
    return None

  def close(self) -> str | None:
    """Writes it down"""
    event, self.event = self.event, None
    if event is None:
      return None
    town = event["why"] not in ("signal", "slow")
    event |= {"name": f"{event['time']:010d}{'-t' * town}.json.gz", "back": BACK, "cell": CELL, "lanes": LANES}
    event["summary"] = summary(event)
    self.folder.mkdir(parents=True, exist_ok=True)
    new = self.folder / "new"
    new.write_bytes(gzip.compress(json.dumps(event, separators=(",", ":"), allow_nan=False).encode(), 5))
    new.replace(self.folder / event["name"])
    for old in [name for name in names(self.folder) if ("-t" in name) == town][KEEP:]:
      with contextlib.suppress(OSError):
        (self.folder / old).unlink()
    trim(self.folder, names(self.folder), self.options.limit)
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
  from openpilot.common.git import get_commit
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  os.nice(10)
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  while CP.carFingerprint != "KIA_EV6":
    time.sleep(60)

  socks = {name: messaging.sub_sock(name, conflate=True) for name in
           ("allAround", "carState", "modelV2", "radarState", "customReservedRawData2", "carControl", "longitudinalPlan")}
  params = Params()
  options = Options(params)
  track_mail = params.get_bool("Ev6MailEnabled")
  next_check = 0.0
  trim(FOLDER, names(), options.limit)
  commit = get_commit()
  shadow, recorder = Shadow(), Recorder(commit=commit, options=options)
  got = {}
  while True:
    time.sleep(EVERY)
    now = time.monotonic()
    try:
      if track_mail and now >= next_check:
        next_check = now + 5
        with contextlib.suppress(OSError, ValueError):
          route = params.get("CurrentRoute")
          home = Path("/data/ev6_mail")
          if route and re.fullmatch(r"[a-zA-Z0-9_.:-]{1,120}", route) and (home / "account.json").is_file():
            tmp = home / "latest.tmp"
            tmp.write_text(route)
            tmp.replace(home / "latest")
            if params.get_bool("Ev6MailAuto"):
              (home / (route + ".route")).touch()
            track_mail = False
      for name, sock in socks.items():
        msg = messaging.recv_one_or_none(sock)
        if msg is not None:
          got[name] = getattr(msg, name), msg.logMonoTime * 1e-9
      step = look(shadow, got, now)
      if step is not None and (name := recorder.take(now, step, shadow.cars)):
        cloudlog.warning(f"overtake recorder: {name}")
    except Exception:
      cloudlog.exception("overtake recorder: begins anew")
      shadow, recorder = Shadow(), Recorder(commit=commit, options=options)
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
  probs = fresh["modelV2"].laneLineProbs if lines else ()
  near_line = (len(lines) == len(probs) == 4 and CS.vEgo > 8 and not CS.leftBlinker and not CS.rightBlinker and not said and
               any(probs[i] > 0.7 and len(lines[i].y) and abs(lines[i].y[0]) < 1.1 for i in (1, 2)))
  set_speed = CS.vCruise / 3.6 if 0 < CS.vCruise < 255 else 0.0
  out = shadow.step(now, CS.vEgo, CS.steeringAngleDeg, around.vehicles, around.front, around.corner, (lead.dRel, lead.vLead) if lead and lead.present else None,
                    set_speed, signal, line, now - t)
  control, plan = fresh.get("carControl"), fresh.get("longitudinalPlan")
  more = {"near_line": near_line, "bend": round(turn_rate(CS.vEgo, CS.steeringAngleDeg) / max(CS.vEgo, 1.0), 5), "accel": round(CS.aEgo, 1), "lead": None,
          "op": bool(control is not None and control.longActive), "want": round(control.actuators.accel, 1) if control is not None else 0.0,
          "plan": str(plan.longitudinalPlanSource) if plan is not None else ""}
  if lead and lead.present:
    more["lead"] = [round(lead.dRel, 1), round(lead.yRel, 1), round(lead.vLead - CS.vEgo, 1), followed(lead, around.vehicles), bool(lead.radar)]
  shadow.cars, shadow.surround = out["cars"], shadow.surround or Surround()
  fine = now - t < 0.3
  more["eight"] = shadow.surround.look(out, CS.vEgo, around.front and fine, around.corner and fine, list(around.still))
  return frame(now, CS.vEgo, out, list(around.still), signal, bool(CS.steeringPressed), bool(CS.brakePressed), more)


def followed(lead, vehicles) -> int | None:
  """Which one of the list is the car that openpilot follows. None: the list doesn't have it, or not for sure"""
  near = [(abs(k.x - k.length / 2 - lead.dRel) + abs(k.y - lead.yRel), k.number) for k in vehicles
          if k.sure and abs(k.x - k.length / 2 - lead.dRel) < max(FOLLOWED[0], 0.1 * lead.dRel) and abs(k.y - lead.yRel) < FOLLOWED[1]]
  return min(near)[1] if near else None


if __name__ == "__main__":
  main()
