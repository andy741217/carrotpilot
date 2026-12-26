"""The car's own front camera, read from recorded CAN, next to what openpilot's model saw at the same time.

Layouts: commaai/opendbc 96c175e hyundai_canfd.dbc (0x1B5, 0x1FA, 0x2BA) and this fork's hyundai_canfd_generated_carrot.dbc (0x2A4). None of them
was checked on an EV6 before: the comparison with the model is that check. Only frames that were received count, our own ones (source 128 and
up) do not.
"""
import math
from collections import Counter, defaultdict

USEFUL = {  # address: (name, what it could give)
  0x1B5: ("原車鏡頭車道線", "左右線的位置、角度、彎度，還有前車距離"),
  0x2A4: ("車道線種類", "左右線的信心、種類、顏色"),
  0x1FA: ("速限標誌", "鏡頭讀到的速限和學校區域"),
  0x2BA: ("頭燈用車輛方位", "前方多台車的左右角度"),
  0x0E5: ("車身動態", "橫擺角速度、橫向加速度"),
  0x04A: ("氣囊感測器", "橫擺角速度、三軸加速度"),
  0x2AF: ("方向盤手握偵測", "手有沒有放在方向盤上"),
  0x11A: ("遠光燈與碰撞輔助", "會車狀態、鏡頭與雷達融合狀態"),
}
LENGTHS = {0x1B5: 20, 0x2A4: 8, 0x1FA: 20, 0x2BA: 32}  # bytes that the fields read here need, a car may send more or fewer than the DBC says
LEAD_LENGTH = 28    # of 0x1B5, for the car ahead in it
COLOURS = {0: "沒有", 1: "白", 2: "黃", 3: "藍"}
# bits of 0x2A4 without a known meaning, those that fit into its 24 bytes: (start, length)
UNKNOWN = ((80, 10), (96, 10), (112, 16), (128, 16), (144, 16), (160, 16), (176, 16))
# 0x2BA, ten vehicles for the headlights: start of the 9 bits of the left and right edge (0.1 degrees, -25), start of the 4 bits of the distance code
VEHICLES = ((32, 41, 59), (50, 64, 219), (73, 82, 223), (91, 100, 227), (109, 118, 231), (128, 137, 235), (146, 155, 239), (164, 173, 243),
            (182, 192, 247), (201, 210, 251))
NO_ANGLE = 501      # from here on the codes are "not used", "default" and "error"
MATCH = 1.5         # degrees between a vehicle of 0x2BA and one of the radar
ASIDE = 2.0         # degrees from straight ahead, nearer the sides cannot be told apart
CAMERA_BACK = 2.0   # m from the front bumper to the camera, about
NARROW, WIDE = 1.2, 2.2  # m, a scooter is narrower and a truck wider
FRESH = 0.15        # s between the camera and the model
STEP = 0.2          # s between two samples of the comparison
GOOD = 2            # quality of a line from which on the camera calls it good
SURE = 0.5          # probability of a line of the model
ENOUGH = 100        # samples
FEW = 20            # samples from which on numbers are shown, with their count
CLEAR = 0.9         # correlation worth showing
MIN_SPREAD = {"左線位置": 0.15, "右線位置": 0.15, "彎度": 0.0005}  # less change than this tells nothing


def bits(raw, start, size, signed=False):
  value = (raw >> start) & ((1 << size) - 1)
  return value - (1 << size) if signed and value >> (size - 1) else value


def lanes(raw):
  """0x1B5. Position in m from the camera, angle in rad, curvature in 1/m, with the signs of the car"""
  out = {}
  for side, at in (("left", 24), ("right", 96)):
    out[side] = {"quality": bits(raw, at, 3), "y": bits(raw, at + 5, 14, True) * 0.0039625, "angle": bits(raw, at + 19, 10, True) * 0.000976563,
                 "curvature": bits(raw, at + 40 if side == "left" else 128, 16, True) * 1e-6}
  out["leadId"], out["lead"] = bits(raw, 192, 8), bits(raw, 212, 12) * 0.05
  return out


def vehicles(raw):
  """0x2BA: (left edge, right edge, distance code) of every vehicle in it, degrees with the sign of the car"""
  out = []
  for a, b, code in VEHICLES:
    left, right = bits(raw, a, 9), bits(raw, b, 9)
    if left < NO_ANGLE and right < NO_ANGLE and left != right:
      out.append((left * 0.1 - 25, right * 0.1 - 25, bits(raw, code, 4)))
  return out


class StockCamera:
  def __init__(self):
    self.seen = Counter()       # (address, source) -> frames
    self.last = {}              # address -> (t, raw) of the source with the most frames
    self.kinds = {side: Counter() for side in ("left", "right")}
    self.colours = {side: Counter() for side in ("left", "right")}
    self.quality = Counter()
    self.samples, self.leads, self.raws = [], [], []
    self.sampled = -1e9
    self.limits = []            # (t, km/h, school zone)
    self.vehicles = Counter()
    self.sides = Counter()      # how many of them the radar has too, for both ways round of the angle
    self.pairs = {1: [], -1: []}  # (distance of the radar, width in m, distance code)
    self.matched = -1e9
    self.alone = []             # one vehicle in 0x2BA and a lead of the radar: (angle, that of the lead, distance, width in m, distance code)
    self.alone_t = -1e9
    self.times = {}             # address -> first and last time
    self.lines = {side: Counter() for side in ("left", "right")}  # quality codes of 0x1B5
    self.bytes = {}             # address -> bytes of a frame
    self.examples = {}          # address -> (what is in it, hex): the frame with the most in it
    self.why = Counter()        # why a frame of the model was not compared

  def can(self, t, frames):
    for f in frames:
      address, source = f.address, f.src
      if source >= 128 or address not in USEFUL:
        continue
      self.seen[address, source] += 1
      if source != self.source(address):
        continue
      self.bytes[address] = len(f.dat)
      self.times[address] = self.times.get(address, (t,))[0], t
      if len(f.dat) < LENGTHS.get(address, 99):
        self.examples.setdefault(address, (0, bytes(f.dat).hex()))
        continue
      raw = int.from_bytes(f.dat, "little")
      full = len(vehicles(raw)) if address == 0x2BA else sum(x in (GOOD, 3) for x in (bits(raw, 24, 3), bits(raw, 96, 3))) if address == 0x1B5 else 0
      if address not in self.examples or full > self.examples[address][0]:
        self.examples[address] = full, bytes(f.dat).hex()
      self.last[address] = t, raw
      if address == 0x2A4:
        for side, kind, colour in (("left", 40, 48), ("right", 44, 52)):
          self.kinds[side][bits(raw, kind, 4)] += 1
          self.colours[side][bits(raw, colour, 4)] += 1
      elif address == 0x1B5:
        self.lines["left"][bits(raw, 24, 3)] += 1
        self.lines["right"][bits(raw, 96, 3)] += 1
      elif address == 0x1FA:
        limit, school = bits(raw, 33, 8), bits(raw, 154, 2) == 1
        limit = limit if 0 < limit < 253 else None
        if not self.limits or self.limits[-1][1:] != (limit, school):
          self.limits.append((t, limit, school))
      elif address == 0x2BA:
        self.vehicles[len(vehicles(raw))] += 1

  def source(self, address):
    """The bus with the most frames: a gateway may repeat a message on another one"""
    return max((s for a, s in self.seen if a == address), key=lambda s: self.seen[address, s])

  def fresh(self, address, t):
    stamp, raw = self.last.get(address, (-1e9, 0))
    return raw if abs(t - stamp) < FRESH else None  # the log is not strictly in the order of time

  @property
  def limit(self):
    return self.limits[-1][1] if self.limits else None

  def model(self, t, m, speed, curvature):
    """m: modelV2. Its lines are y right, from the camera of the C4"""
    if t - self.sampled < STEP and t >= self.sampled:
      return
    self.sampled = t
    probs = list(m.laneLineProbs)
    self.why["n"] += 1
    if len(probs) != 4 or speed < 5.0:
      self.why["slow"] += len(probs) == 4
      return
    left, right = (float(m.laneLines[i].y[0]) for i in (1, 2))
    sure = min(probs[1], probs[2]) > SURE
    raw = self.fresh(0x1B5, t)
    self.why["old"] += raw is None
    if raw is not None:
      seen = lanes(raw)
      good = min(seen[s]["quality"] for s in seen if s in ("left", "right")) >= GOOD and max(seen[s]["quality"] for s in ("left", "right")) < 4
      self.quality["n"] += 1
      self.quality["camera"] += good
      self.quality["model"] += sure
      self.quality["both"] += good and sure
      if good and sure:
        self.samples.append((left, right, curvature, seen["left"]["y"], seen["right"]["y"], (seen["left"]["curvature"] + seen["right"]["curvature"]) / 2))
    raw = self.fresh(0x2A4, t)
    if raw is not None and sure:
      self.raws.append((left, right, curvature, *(bits(raw, *place, True) for place in UNKNOWN)))

  def follow(self, t, lead):
    """One vehicle in 0x2BA while the radar follows one: is it the same? Nothing is chosen here, so chance cannot help"""
    raw = self.fresh(0x2BA, t)
    if raw is None or not lead.present or not lead.radar or not 5 < lead.dRel < 120 or 0 <= t - self.alone_t < STEP:
      return
    seen = vehicles(raw)
    if len(seen) == 1:
      self.alone_t = t
      left, right, code = seen[0]
      away = lead.dRel + CAMERA_BACK
      self.alone.append(((left + right) / 2, math.degrees(math.atan2(-lead.yRel, away)), lead.dRel,
                         2 * away * math.tan(math.radians(abs(right - left)) / 2), code))

  def radar(self, t, lead):
    self.follow(t, lead)
    raw = self.fresh(0x1B5, t)
    if raw is None or self.bytes[0x1B5] < LEAD_LENGTH or not lead.present or not lead.radar or lead.dRel < 3:
      return
    if self.leads and 0 <= t - self.leads[-1][0] < STEP:
      return
    seen = lanes(raw)
    if seen["leadId"] and 0 < seen["lead"] < 204:
      self.leads.append((t, lead.dRel, seen["lead"]))

  def tracks(self, t, points):
    """points: those of the radar, y left. Is there one where 0x2BA has a vehicle? The wrong way round of the angle shows what chance gives"""
    if 0 <= t - self.matched < STEP:
      return
    raw = self.fresh(0x2BA, t)
    if raw is None:
      return
    self.matched = t
    radar = [(math.degrees(math.atan2(-p.yRel, p.dRel + CAMERA_BACK)), p.dRel) for p in points if p.measured and 5 < p.dRel < 120]
    for left, right, code in vehicles(raw):
      middle = (left + right) / 2
      if radar and abs(middle) > ASIDE:
        self.sides["n"] += 1
      for sign in (1, -1):
        near = [d for angle, d in radar if abs(angle - sign * middle) < MATCH]
        if not near:
          continue
        if abs(middle) > ASIDE:
          self.sides[sign] += 1
        if max(near) - min(near) < 3:  # one vehicle, not two behind each other
          d = min(near)
          self.pairs[sign].append((d, 2 * (d + CAMERA_BACK) * math.tan(math.radians(abs(right - left)) / 2), code))

  # ---- result ----
  def headlights(self):
    n = self.sides["n"]
    if n < FEW:
      return None
    sign = 1 if self.sides[1] >= self.sides[-1] else -1
    pairs = self.pairs[sign]
    widths, codes = sorted(w for _, w, _ in pairs), defaultdict(list)
    for d, _, code in pairs:
      codes[code].append(d)
    def share(count):
      return round(100 * count / len(widths)) if widths else 0
    return {"samples": n, "found": round(100 * self.sides[sign] / n), "chance": round(100 * self.sides[-sign] / n),
            "width": round(widths[len(widths) // 2], 1) if widths else None, "narrow": share(sum(w < NARROW for w in widths)),
            "wide": share(sum(w > WIDE for w in widths)),
            "codes": [[code, round(sorted(d)[len(d) // 2])] for code, d in sorted(codes.items()) if len(d) >= 20]}

  def ahead(self):
    import numpy as np
    if len(self.alone) < FEW:
      return None
    angle, bearing, away, width, code = np.array(self.alone, float).T
    spread = np.std(angle) > 0.2 and np.std(bearing) > 0.2
    out = {"samples": len(angle), "agree": round(float(np.corrcoef(angle, bearing)[0, 1]), 2) if spread else None,
           "width": [round(float(w), 1) for w in np.percentile(width, (25, 50, 75))], "narrow": round(100 * float(np.mean(width < NARROW))),
           "wide": round(100 * float(np.mean(width > WIDE))), "codes": []}
    sign = -1 if out["agree"] is not None and out["agree"] < 0 else 1
    out["differ"] = round(float(np.median(np.abs(sign * angle - bearing))), 1)
    for k in sorted(set(code)):
      d = away[code == k]
      if len(d) >= 5:
        out["codes"].append([int(k), *(round(float(x)) for x in np.percentile(d, (10, 90))), round(float(np.median(width[code == k])), 1)])
    return out

  def compare(self):
    import numpy as np
    if len(self.samples) < FEW:
      return None
    left, right, curvature, a, b, bend = np.array(self.samples, float).T
    def relation(x, y):
      return float(np.corrcoef(x, y)[0, 1]) if np.std(x) > 1e-9 and np.std(y) > 1e-9 else 0.0
    # which way is positive for the camera is measured, not assumed: its left line is at the left
    sign = 1.0 if np.median(a) < np.median(b) else -1.0
    a, b = sign * a, sign * b
    centre, own = (a + b) / 2, (left + right) / 2
    return {"samples": len(left), "widthCamera": round(float(np.median(b - a)), 2), "widthModel": round(float(np.median(right - left)), 2),
            "centreCamera": round(float(np.median(centre)), 2), "centreModel": round(float(np.median(own)), 2),
            "differ": round(float(np.median(np.abs((centre - own) - np.median(centre - own)))), 2),
            "agree": round(relation(centre, own), 2), "bend": round(abs(relation(bend, curvature)), 2)}

  def guesses(self):
    """Unknown bits of 0x2A4 that move together with something that is known"""
    import numpy as np
    if len(self.raws) < ENOUGH:
      return []
    data, out = np.array(self.raws, float), []
    for i, (start, size) in enumerate(UNKNOWN):
      field = data[:, 3 + i]
      if np.std(field) < 1:
        continue
      best = None
      for name, known in zip(MIN_SPREAD, data[:, :3].T, strict=True):
        if np.std(known) < MIN_SPREAD[name]:
          continue
        r = float(np.corrcoef(field, known)[0, 1])
        if abs(r) >= CLEAR and (best is None or abs(r) > abs(best["r"])):
          slope = float(np.polyfit(field, known, 1)[0])
          best = {"bits": f"{start}|{size}", "like": name, "r": round(r, 2), "scale": float(f"{slope:.2g}")}
      if best:
        out.append(best)
    return out

  def rate(self, address, sources):
    first, last = self.times.get(address, (0, 0))
    return round((self.seen[address, sources[0]] - 1) / (last - first), 1) if last > first else None

  def report(self):
    messages = []
    for address, (name, gives) in USEFUL.items():
      sources = sorted((s for a, s in self.seen if a == address), key=lambda s: -self.seen[address, s])
      messages.append({"id": f"0x{address:03X}", "name": name, "gives": gives, "bus": sources[0] if sources else None, "bytes": self.bytes.get(address),
                       "hz": self.rate(address, sources),
                       "frames": self.seen[address, sources[0]] if sources else 0})
    n = self.quality["n"]
    leads = sorted(abs(own - seen) for _, own, seen in self.leads)
    total = sum(self.vehicles.values())
    def shares(counter, names=None):
      every = sum(counter.values())
      return [[names.get(k, f"代碼 {k}") if names else f"代碼 {k}", round(100 * v / every)] for k, v in counter.most_common(3)] if every else []
    n0, why = self.why["n"], None
    if 0x1B5 not in self.bytes:
      why = "這趟沒有 0x1B5"
    elif self.bytes[0x1B5] < LENGTHS[0x1B5]:
      why = f"0x1B5 只有 {self.bytes[0x1B5]} bytes，和公開資料不同，要重新解讀"
    elif not n0:
      why = "這趟沒有模型的完整紀錄"
    elif not n:
      why = f"沒有可比的時刻：{round(100 * self.why['slow'] / n0)}% 的時間低於 18 km/h"
    elif len(self.samples) < FEW:
      why = f"兩邊同時看清兩條線的時刻太少（{len(self.samples)} 次）"
    return {"messages": messages, "why": why, "examples": [[f"0x{a:03X}", text] for a, (_, text) in sorted(self.examples.items()) if a in LENGTHS],
            "sides": self.sides["n"], "most": max((k for k, v in self.vehicles.items() if v), default=0),
            "quality": {k: round(100 * self.quality[k] / n) for k in ("camera", "model", "both")} if n else None,
            "lanes": self.compare(),
            "lead": {"samples": len(leads), "differ": round(leads[len(leads) // 2], 1)} if len(leads) >= FEW else None,
            "kinds": {s: shares(self.kinds[s]) for s in self.kinds}, "colours": {s: shares(self.colours[s], COLOURS) for s in self.colours},
            "headlights": self.headlights(), "ahead": self.ahead(), "quality1b5": {s: shares(self.lines[s]) for s in self.lines},
            "guesses": self.guesses(), "vehicles": round(sum(k * v for k, v in self.vehicles.items()) / total, 1) if total else None}
