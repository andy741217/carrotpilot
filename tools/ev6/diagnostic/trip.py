
"""What happened on a drive, for the driver: warnings, who had the car, corrections, braking, turns, the model and the C4 itself.

Reads saved logs only. Prints no position. The thresholds below pick what is worth a look, they are not limits of the car.
"""
import sys
import time
from collections import Counter, deque
from pathlib import Path

from camera import StockCamera
from follow import Follow

ROUTINE = ("preLaneChange", "laneChange", "gasPressedOverride", "steerOverride", "lkasEnable", "lkasDisable", "buttonEnable", "buttonCancel",
           "pcmEnable", "pcmDisable", "pedalPressed", "startup", "reverseGear", "resumeRequired", "brakeHold", "wrongGear", "doorOpen", "seatbeltNotLatched",
           "parkBrake", "wrongCarMode", "belowEngageSpeed", "speedLimit", "silent", "userBookmark")
MAX_GAP = 0.5        # s between two samples that still count as one stretch
CORRECTION = 1.0     # s of the driver's hand against or with openpilot's steering
PUSH = 1.0           # s of the driver's foot on the accelerator
HARD_BRAKE = -2.5    # m/s^2
HARD_FOR = 0.3       # s
TTC = 2.5            # s to the car ahead
CLOSE = 0.8          # s behind the car ahead
BLINK = 3.0          # s after the blinker that still belong to it
LONG_FRAME = 0.050   # s, the model runs 20 times a second
APART = 0.8          # m/s^2 between the steering of the Parallax head and that of Big
APART_FOR = 0.5      # s
MIN_APART_SPEED = 5  # m/s, slower both of them swing a lot
SIDE = 0.2           # m/s^2, from which on Big wanted to go to one side of the head
MAX_EVENTS = 300
TAIWAN = 8 * 3600


class Stretch:
  """Something that goes on for a while: calls done(start, seconds, worst) when it ends after at least `least` seconds."""
  def __init__(self, least, done, worse=lambda a, b: abs(b) > abs(a)):
    self.least, self.done, self.worse = least, done, worse
    self.start = self.last = self.worst = None

  def feed(self, t, on, value=0.0):
    if self.start is not None and (not on or t - self.last > MAX_GAP or t < self.last):
      self.end()
    if on:
      if self.start is None:
        self.start, self.worst = t, value
      self.last = t
      if self.worse(self.worst, value):
        self.worst = value

  def end(self):
    start, self.start = self.start, None
    if start is not None and self.last - start >= self.least:
      self.done(start, self.last - start, self.worst)


class Trip:
  def __init__(self):
    self.start = self.clock = None
    self.t = 0.0
    self.events, self.rows, self.turns = [], {}, []
    self.follow = Follow()
    self.time = Counter()     # seconds
    self.count = Counter()
    self.peak = {}
    self.total = Counter()    # name -> (sum) and name + "_n"
    self.heads, self.versions = Counter(), []
    self.meters = 0.0
    self.speed = self.top = 0.0
    self.car_t = self.model_t = self.frame = self.lead_t = None
    self.lat = self.long = self.enabled = False
    self.brake_t = self.blink_t = -1e9
    self.reasons, self.reasons_t, self.system = [], -1e9, False
    self.alert, self.alert_type = None, ""
    self.lane_change = "off"
    self.chestnut = None
    self.thermal = "ok"
    self.fault = False
    self.reader = None
    self.full = self.short = self.missing = 0
    self.correction = Stretch(CORRECTION, self.corrected)
    self.push = Stretch(PUSH, lambda t, s, _: self.event(t, "接手", f"你踩電門 {s:.1f} 秒，OP 讓你加速"))
    self.braking = Stretch(HARD_FOR, self.braked)
    self.closing = Stretch(0.2, lambda t, s, w: self.event(t, "跟車", f"很快接近前車，照當時速度最短 {w:.1f} 秒會碰到", 2),
                           lambda a, b: b < a)
    self.can = Stretch(0.2, lambda t, s, _: self.event(t, "系統", f"車輛 CAN 資料異常 {s:.1f} 秒"))
    self.brake_by = Counter()
    self.camera = StockCamera()
    self.curvature, self.head, self.straight = 0.0, None, False
    self.apart = deque(maxlen=400)  # (t, m/s^2 that the head goes farther to the right than Big), 20 s
    self.two = Stretch(APART_FOR, self.disagreed)
    self.pair = Counter()

  # ---- collecting ----
  def event(self, t, kind, text, level=1):
    self.count[kind] += 1
    self.events.append({"t": t, "kind": kind, "text": text, "level": level, "kmh": round(self.at(t))})
    return self.events[-1]

  def at(self, t):
    row = self.rows.get(int(t - self.start)) if self.start is not None else None
    return row["kmh"] if row else self.speed * 3.6

  def top_of(self, name, value):
    if value == value:
      self.peak[name] = max(self.peak.get(name, value), value)

  def mean_of(self, name, value):
    if value == value:
      self.total[name] += value
      self.total[name + "_n"] += 1

  def mean(self, name):
    n = self.total[name + "_n"]
    return self.total[name] / n if n else None

  def corrected(self, t, seconds, torque):
    side = "左" if torque > 0 else "右"
    self.count["往" + side] += 1
    self.event(t, "修正", f"OP 轉向時，你往{side}出力 {seconds:.1f} 秒")
    # where Big wanted to go before the hand took over
    before = [d for when, d in self.apart if t - 1.0 <= when <= t + 0.3]
    if len(before) >= 10:
      mean = sum(before) / len(before)
      big = "左" if mean > SIDE else "右" if mean < -SIDE else ""
      self.pair["same" if big == side else "none" if not big else "other"] += 1

  def disagreed(self, t, seconds, worst):
    self.event(t, "模型不同調", f"Parallax 比 Big 偏{'右' if worst > 0 else '左'}，最多差 {abs(worst):.1f} m/s²，{seconds:.1f} 秒", 2)

  def braked(self, t, seconds, worst):
    who = self.brake_by.most_common(1)[0][0] if self.brake_by else "其他"
    self.brake_by.clear()
    self.count["急煞 " + who] += 1
    self.event(t, "急煞", f"{who}煞車，最大 {-worst:.1f} m/s²，{seconds:.1f} 秒", 2)

  def feed(self, e):
    kind, t = e.which(), e.logMonoTime / 1e9
    handler = getattr(self, "on_" + kind, None)
    if handler is None:
      return
    if self.start is None and kind == "carState":
      self.start = t
    self.t = max(self.t, t)
    handler(t, getattr(e, kind))

  def on_initData(self, t, d):
    version = f"{d.gitBranch} {d.gitCommit[:8]}"
    if version not in self.versions:
      self.versions.append(version)
    for entry in getattr(getattr(d, "params", None), "entries", ()):
      if entry.key == "Ev6CityDelay":
        self.follow.setting = bytes(entry.value) == b"1"

  def on_lateralDelay(self, t, d):
    self.follow.delay(d.lateralDelay)

  def on_clocks(self, t, c):
    if c.wallTimeNanos > 1.6e18:
      self.clock = c.wallTimeNanos / 1e9 - t

  def on_carState(self, t, cs):
    dt = t - self.car_t if self.car_t is not None else 0.0
    dt = dt if 0 < dt <= MAX_GAP else 0.0
    self.car_t, self.speed = t, max(0.0, cs.vEgo)
    self.top = max(self.top, self.speed)
    self.meters += self.speed * dt
    self.time["all"] += dt
    if self.speed > 0.3:
      self.time["moving"] += dt
      for name, on in (("lat", self.lat), ("long", self.long), ("both", self.lat and self.long)):
        self.time[name] += dt * on
    if cs.brakePressed:
      self.brake_t = t
    if cs.leftBlinker or cs.rightBlinker:
      self.blink_t = t
    self.correction.feed(t, self.lat and cs.steeringPressed and self.speed > 1.5 and t - self.blink_t > BLINK, cs.steeringTorque)
    self.push.feed(t, self.enabled and cs.gasPressed)
    hard = cs.aEgo < HARD_BRAKE and self.speed > 1.0
    if hard:
      self.brake_by["你踩的" if cs.brakePressed else "OP " if self.long else "其他"] += 1
    self.braking.feed(t, hard, cs.aEgo)
    if not hard:
      self.brake_by.clear()
    self.can.feed(t, not cs.canValid)
    fault = cs.steerFaultTemporary or cs.steerFaultPermanent
    if fault and not self.fault and self.speed > 1.5:
      self.event(t, "系統", "方向機回報故障" + ("（持續）" if cs.steerFaultPermanent else "（暫時）"), 2)
    self.fault = fault
    if cs.stockAeb or cs.stockFcw:
      if t - self.peak.get("aeb_t", -1e9) > 5:
        self.event(t, "警告", "原車自動緊急煞車" if cs.stockAeb else "原車碰撞警告", 3)
      self.peak["aeb_t"] = t
    row = self.rows.setdefault(int(t - self.start), {})
    row["kmh"], row["angle"] = self.speed * 3.6, cs.steeringAngleDeg
    row["mode"] = self.lat + 2 * self.long
    row["accel"] = min(row.get("accel", 9.0), cs.aEgo)
    if self.camera.limit:
      row["limit"] = self.camera.limit

  def on_carControl(self, t, cc):
    self.lat, self.long = cc.latActive, cc.longActive

  def on_controlsState(self, t, c):
    self.curvature = c.curvature

  def on_can(self, t, frames):
    self.camera.can(t, frames)

  def on_modelDataV2SP(self, t, m):
    """Big's own steering, written since the version with this report. It comes right after the modelV2 of the same frame"""
    if self.head is None or not m.modelCurvature:
      return
    head, self.head = self.head, None
    apart = (head - m.modelCurvature) * self.speed ** 2
    use = self.lat and self.speed > MIN_APART_SPEED and self.lane_change == "off" and t - self.blink_t > BLINK
    self.two.feed(t, use and abs(apart) > APART, apart)
    if not use:
      return
    self.apart.append((t, apart))
    self.pair["n"] += 1
    self.pair["far"] += abs(apart) > APART
    self.mean_of("apart", abs(apart))
    if abs(self.curvature) < 0.001:
      self.mean_of("lean", apart)

  def on_onroadEvents(self, t, events):
    reasons = [str(x.name) for x in events if x.userDisable or x.softDisable or x.immediateDisable]
    if reasons:
      self.reasons, self.reasons_t = reasons, t
      self.system = any(x.softDisable or x.immediateDisable for x in events)

  def on_selfdriveState(self, t, s):
    if self.enabled and not s.enabled:
      known = self.reasons if abs(t - self.reasons_t) < 1.5 else []
      if known and self.system:
        self.event(t, "退出", f"系統要求接手：{'、'.join(known)}", 3)
      elif t - self.brake_t < 0.6:
        self.event(t, "退出", "你踩煞車")
      else:
        self.event(t, "退出", f"OP 關閉：{'、'.join(known)}" if known else "OP 關閉，紀錄裡沒有原因")
    elif s.enabled and not self.enabled:
      self.count["啟動"] += 1
    self.enabled = s.enabled
    if s.alertType != self.alert_type:
      self.alert, self.alert_type = None, s.alertType
      if s.alertType and not s.alertType.startswith(ROUTINE):
        level = {"normal": 1, "userPrompt": 2, "critical": 3}.get(str(s.alertStatus), 1)
        text = " / ".join(x for x in (s.alertText1, s.alertText2) if x) or "（沒有文字）"
        self.alert = self.event(t, "警告", f"{text}　[{s.alertType.split('/')[0]}]", level)
        self.alert["since"] = t
    if self.alert is not None:
      self.alert["seconds"] = round(t - self.alert["since"], 1)

  def on_radarState(self, t, r):
    lead, dt = r.leadOne, t - self.lead_t if self.lead_t is not None else 0.0
    self.camera.radar(t, lead)
    self.lead_t = t
    dt = dt if 0 < dt <= MAX_GAP else 0.0
    follows = lead.present and lead.dRel > 0 and self.speed > 8.0
    if follows:
      gap = lead.dRel / self.speed
      self.time["follow"] += dt
      self.time["close"] += dt * (gap < CLOSE)
      self.mean_of("gap", gap)
      self.peak["gap"] = min(self.peak.get("gap", gap), gap)
    ttc = lead.dRel / -lead.vRel if lead.present and lead.vRel < -1.0 and self.speed > 3.0 else 99.0
    self.closing.feed(t, 0 < ttc < TTC, ttc)
    if self.start is not None:
      row = self.rows.setdefault(int(t - self.start), {})
      if lead.present:
        row["lead"] = lead.dRel

  def on_radarTracks(self, t, r):
    self.camera.tracks(t, r.points)

  def on_drivingModelData(self, t, m):
    state = str(m.meta.laneChangeState)
    if state == "laneChangeStarting" and self.lane_change != state:
      self.event(t, "變換車道", "OP 往" + {"left": "左", "right": "右"}.get(str(m.meta.laneChangeDirection), "？") + "變換車道", 0)
    self.lane_change = state

  def on_modelV2(self, t, m):
    if self.frame is not None and self.model_t is not None and 0 < t - self.model_t < 2.0:
      lost = m.frameId - self.frame - 1
      if 0 < lost < 60:
        self.count["frames_lost"] += lost
        if lost >= 4:
          self.event(t, "系統", f"模型停頓，少了 {lost} 個畫面（約 {lost / 20:.1f} 秒）", 2)
    self.frame, self.model_t = m.frameId, t
    self.count["frames"] += 1
    self.count["slow"] += m.modelExecutionTime > LONG_FRAME
    self.count["big"] += m.big
    self.count["nav"] += m.parallaxNav
    self.count["fallback"] += m.parallaxFallback
    self.count["assist"] += m.action.laneAssistOn
    self.mean_of("model", m.modelExecutionTime * 1000)
    self.top_of("model", m.modelExecutionTime * 1000)
    self.heads[m.parallaxHead or "不是 Parallax"] += 1
    self.head = m.action.headCurvature if m.parallaxHead and m.big else None
    self.camera.model(t, m, self.speed, self.curvature)

  def on_deviceState(self, t, d):
    cores = list(d.cpuUsagePercent)
    self.top_of("temp", d.maxTempC)
    self.mean_of("temp", d.maxTempC)
    self.top_of("memory", d.memoryUsagePercent)
    self.mean_of("power", d.powerDrawW)
    if cores:
      self.mean_of("cpu", sum(cores) / len(cores))
      self.top_of("core", max(cores))
    self.peak["free"] = min(self.peak.get("free", 100.0), d.freeSpacePercent)
    status = str(d.thermalStatus)
    if status != self.thermal and status in ("overheated", "critical"):
      self.event(t, "系統", f"C4 過熱，{d.maxTempC:.0f} °C", 3)
    self.thermal = status
    if self.chestnut and not d.chestnutPresent:
      self.event(t, "系統", "Chestnut 斷線", 3)
    self.chestnut = d.chestnutPresent
    self.count["chestnut"] += d.chestnutPresent
    self.count["device"] += 1
    if self.start is not None and t >= self.start:
      self.rows.setdefault(int(t - self.start), {})["temp"] = d.maxTempC

  def on_chestnutState(self, t, c):
    self.top_of("egpu", c.tempC)
    self.top_of("egpu_w", c.powerDrawW)
    if c.supplyFault and t - self.peak.get("supply_t", -1e9) > 10:
      self.event(t, "系統", "Chestnut 回報供電異常", 3)
    if c.supplyFault:
      self.peak["supply_t"] = t

  on_chestnutGpuState = on_chestnutState

  # ---- segments ----
  def begin(self, full):
    """A new segment. Only a full log has enough samples to judge a turn."""
    self.full += full
    self.short += not full
    self.reader = None
    if full:
      folder = str(Path(__file__).resolve().parents[1])
      if folder not in sys.path:
        sys.path.insert(0, folder)
      from turn_check import Reader
      self.reader = Reader()

  def turn(self, e):
    if self.reader is not None:
      self.reader.feed(e)

  def finish(self):
    """The end of a segment: its sharp turns."""
    reader, self.reader = self.reader, None
    if reader is None or len(reader.rows) < 50 or self.start is None:
      return
    import numpy as np
    from turn_check import judge, turns
    rows = np.array(reader.rows, dtype=float)
    self.follow.add(rows)
    for a, b in turns(rows):
      r = rows[max(0, np.searchsorted(rows[:, 0], rows[a, 0] - 1)):np.searchsorted(rows[:, 0], rows[b, 0] + 1)]
      if (r[:, 6] > 0).mean() < 0.5:
        continue
      n, verdicts = judge(r)
      side = "左" if r[np.abs(r[:, 2]).argmax(), 2] > 0 else "右"
      good = verdicts == ["有跟上模型"]
      self.turns.append({"t": float(rows[a, 0]), "side": side, "kmh": round(n["speed"]), "model": round(n["model"]), "angle": round(n["angle"]),
                         "torque": round(100 * n["torque"]), "verdict": "；".join(verdicts), "good": good})

  # ---- result ----
  def second(self, t):
    return max(0, int(t - (self.start or t)))

  def stamp(self, t):
    return time.strftime("%H:%M:%S", time.gmtime(t + self.clock + TAIWAN)) if self.clock else None

  def highlights(self):
    out, c = [], self.count
    def add(level, text):
      out.append({"level": level, "text": text})
    serious = sum(e["level"] == 3 for e in self.events)
    add(3 if serious else 0, f"嚴重事件 {serious} 件，請看下面紅色的" if serious else "紀錄裡沒有嚴重警告")
    if c["frames_lost"]:
      share = 100 * c["frames_lost"] / (c["frames"] + c["frames_lost"])
      add(2 if share > 0.5 else 1, f"模型少了 {c['frames_lost']} 個畫面（{share:.2f}%）")
    left, right = c["往左"], c["往右"]
    if left + right:
      lean = "，多半往左，OP 可能偏右" if left >= 3 and left >= 3 * right else "，多半往右，OP 可能偏左" if right >= 3 and right >= 3 * left else ""
      add(2 if lean else 1, f"OP 轉向時你出力修正 {left + right} 次（往左 {left}、往右 {right}）{lean}")
    bad = sum(not x["good"] for x in self.turns)
    if self.turns:
      add(2 if bad else 0, f"OP 轉了 {len(self.turns)} 個大彎，{bad} 個值得看" if bad else f"OP 轉了 {len(self.turns)} 個大彎，都有跟上模型")
    if c["急煞"]:
      add(2, f"急煞 {c['急煞']} 次（你踩的 {c['急煞 你踩的']}、OP {c['急煞 OP ']}）")
    if c["跟車"]:
      add(2, f"很快接近前車 {c['跟車']} 次")
    if c["模型不同調"]:
      add(1, f"Parallax 和 Big 方向差很多 {c['模型不同調']} 次")
    if self.pair["same"] + self.pair["other"] >= 3:
      add(1, f"你修正時，Big 有 {self.pair['same']} 次和你同一邊、{self.pair['other']} 次相反")
    if self.peak.get("free", 100) < 10:
      add(2, f"C4 剩餘空間只有 {self.peak['free']:.0f}%")
    return out

  def report(self):
    for stretch in (self.two, self.correction, self.push, self.braking, self.closing, self.can):
      stretch.end()
    def number(value, digits=1):
      return None if value is None else round(value, digits)
    moving, c, frames = self.time["moving"], self.count, self.count["frames"]
    def share(value, total):
      return round(100 * value / total, 1) if total else None
    events = []
    for e in sorted(self.events, key=lambda e: e["t"]):
      extra = f"，{e['seconds']:.1f} 秒" if e.get("seconds") else ""
      events.append({"second": self.second(e["t"]), "clock": self.stamp(e["t"]), "kind": e["kind"], "text": e["text"] + extra, "level": e["level"],
                     "kmh": e["kmh"]})
    kept = events
    if len(events) > MAX_EVENTS:  # the serious ones always stay
      order = sorted(range(len(events)), key=lambda i: -events[i]["level"])[:MAX_EVENTS]
      kept = [events[i] for i in sorted(order)]
    timeline = [{"s": s} | {k: round(v, 1) for k, v in row.items()} for s, row in sorted(self.rows.items()) if "kmh" in row]
    return {
      "version": 1, "versions": self.versions, "clock": self.stamp(self.start) if self.start else None,
      "segments": {"full": self.full, "short": self.short, "missing": self.missing},
      "minutes": number(self.time["all"] / 60), "movingMinutes": number(moving / 60), "km": number(self.meters / 1000),
      "average": number(self.meters / moving * 3.6 if moving else None), "top": number(self.top * 3.6),
      "lateral": share(self.time["lat"], moving), "longitudinal": share(self.time["long"], moving), "both": share(self.time["both"], moving),
      "counts": {k: c[k] for k in ("啟動", "退出", "接手", "修正", "往左", "往右", "急煞", "跟車", "變換車道", "警告", "系統", "模型不同調")},
      "follow": {"minutes": number(self.time["follow"] / 60), "average": number(self.mean("gap"), 2), "least": number(self.peak.get("gap"), 2),
                 "close": share(self.time["close"], self.time["follow"])},
      "model": {"heads": dict(self.heads), "big": share(c["big"], frames), "nav": share(c["nav"], frames), "fallback": c["fallback"],
                "assist": share(c["assist"], frames), "average": number(self.mean("model")), "longest": number(self.peak.get("model")),
                "slow": share(c["slow"], frames), "lost": c["frames_lost"], "frames": frames},
      "device": {"temp": number(self.peak.get("temp")), "tempAverage": number(self.mean("temp")), "cpu": number(self.mean("cpu")),
                 "core": number(self.peak.get("core")), "memory": number(self.peak.get("memory")), "power": number(self.mean("power")),
                 "free": number(self.peak.get("free")), "chestnut": share(c["chestnut"], c["device"]), "chestnutTemp": number(self.peak.get("egpu")),
                 "chestnutPower": number(self.peak.get("egpu_w"))},
      "pair": {"samples": self.pair["n"], "average": number(self.mean("apart"), 2), "lean": number(self.mean("lean"), 2),
               "far": share(self.pair["far"], self.pair["n"]), "same": self.pair["same"], "other": self.pair["other"], "none": self.pair["none"]},
      "camera": self.camera.report(), "closely": self.follow.report(),
      "limits": [{"second": self.second(t), "clock": self.stamp(t), "limit": v, "school": school} for t, v, school in self.camera.limits][:200],
      "highlights": self.highlights(), "events": kept, "eventsLeftOut": len(events) - len(kept),
      "turns": [x | {"second": self.second(x["t"]), "clock": self.stamp(x["t"])} for x in self.turns], "timeline": timeline}
