"""The next maneuver out of the notification that Google Maps shows while it guides, e.g. "50 公尺 · 向左轉進入長溪路二段".

The phone app reads it and posts it to the phone page's server (system/mapweb), which keeps the last one in memory. navd makes a navInstruction of
it while the driver has no route of our own. Google says neither where the junction is nor its angle, and rounds the distance to 10 m. Between two
notifications the distance goes on with the speed of the car.

Only wording that is known counts. Anything else is shown as text, and the car does nothing for it.
"""
import json
import os
import re
from pathlib import Path

from openpilot.common.hardware.hw import Paths

PARAM = "Ev6GoogleGuide"  # 0 off, 1 show, 2 also signal and slow down, 3 also turn
OFF, SHOW, SLOW, TURN = 0, 1, 2, 3
FILE = Path(Paths.shm_path()) / "ev6_google_guide.json"
SILENCE = 6.0      # s without the phone, which repeats every 2 s
OLDEST = 5.0       # s: a distance that was this old when it was first seen says nothing about where the car is
AT_TURN = 2.0      # m: it stays here while Google still shows the turn. For the rest of navigation a turn is over at -10, and that part goes on
                   # by itself between two updates of navd, up to 10 m in a second
PASSED = -20.0     # m: Google still shows it here, so the car did not turn or the distance is wrong
FARTHEST = 1e6     # m

DISTANCE = re.compile(r"^\s*(\d[\d,]*(?:\.\d+)?)\s*(公尺|公里|m|km)\s*[·•]\s*(.+)$", re.S)
UNITS = {"公尺": 1.0, "m": 1.0, "公里": 1000.0, "km": 1000.0}
THEN = re.compile(r"[，,。;；]|然後|接著|隨後")  # what comes after belongs to the maneuver after
ROAD = re.compile(r"(?:進入|朝|前往|走上|到)(.+?)(?:前進|方向)?$")
SIDE = {"左": "left", "右": "right"}
RAMP = ("匝道", "交流道", "出口", "閘道")


def clean(text) -> str:
  return " ".join("".join(c if c.isprintable() else " " for c in text).split())


def maneuver(words) -> tuple[str, str]:
  """(type, modifier) as Mapbox names them, ('', '') when it is not certain"""
  words = THEN.split(words)[0]
  if "迴轉" in words or "回轉" in words:
    return "turn", "uturn"
  if "圓環" in words and not re.search(r"[左右]轉", words):  # a road or a stop can be named after one
    return "roundabout", "straight"
  sharp = re.findall(r"(?:向|往)?([左右])(?:急轉|側急轉)|急(?:向|往)?([左右])轉", words)
  slight = re.findall(r"(?:稍微?|略|微)(?:向|往|靠)?([左右])|[靠偏]([左右])", words)
  plain = re.findall(r"([左右])轉", words)
  sides = {SIDE[a or b] for a, b in sharp + slight} | {SIDE[a] for a in plain}
  if len(sides) > 1:
    return "", ""
  if sides:
    side = sides.pop()
    if any(word in words for word in RAMP):  # these are driven through fast, they are no junction
      return "off ramp", f"slight {side}"
    if slight:
      return "turn", f"slight {side}"
    return "turn", f"sharp {side}" if sharp else side
  if re.search(r"直行|繼續|前進$", words):
    return "continue", "straight"
  return "", ""


def parse(title) -> dict:
  """distance in m, None when it is not said"""
  title = clean(title)
  found = DISTANCE.match(title)
  distance, words = (float(found[1].replace(",", "")) * UNITS[found[2]], found[3]) if found else (None, title)
  kind, modifier = maneuver(words)
  road = ROAD.search(THEN.split(words)[0])
  return {"distance": distance, "type": kind, "modifier": modifier, "words": words, "road": road[1] if road else words}


def keep(data, now, file=None):
  """What the phone sent: {"id": one per notification, "title": its text, "" = no guidance, "age": s since it came}. Raises when something is off"""
  title, number, age = data["title"], data["id"], data["age"]
  if not isinstance(title, str) or len(title) > 300 or isinstance(number, bool) or not isinstance(number, int) or not 0 <= number < 1 << 53:
    raise ValueError("guide")
  if isinstance(age, bool) or not isinstance(age, (int, float)) or not 0 <= age < 1e6:
    raise ValueError("age")
  file = file or FILE
  new = file.with_suffix(".new")
  new.write_text(json.dumps({"id": number, "title": clean(title), "since": now - age, "time": now}))
  os.replace(new, file)


class GoogleGuide:
  """What Google says now, the distance going on with the car"""
  def __init__(self, file=None):
    self.file = file or FILE
    self.id = None
    self.now = None  # what parse() made of the last text
    self.distance = None
    self.last = None  # s, of the update before

  def forget(self):
    self.id = self.now = self.distance = None

  def update(self, now, v_ego) -> dict | None:
    """parse() with the distance of this moment. distance None: nothing may be done with it"""
    driven, self.last = max(v_ego, 0.0) * (min(max(now - self.last, 0.0), SILENCE) if self.last is not None else 0.0), now
    try:
      seen = json.loads(self.file.read_text())
      number, title, since, time = seen["id"], seen["title"], float(seen["since"]), float(seen["time"])
    except (OSError, ValueError, KeyError, TypeError):
      number = title = None
    if not title or not 0.0 <= now - time <= SILENCE:
      self.forget()
      return None
    if number != self.id:
      before, self.now, self.id = self.now, parse(title), number
      if self.now["distance"] is not None:
        old = now - since
        self.distance = self.now["distance"] - max(v_ego, 0.0) * old if 0.0 <= old < OLDEST else None
      elif self.distance is not None and before is not None and before["words"] == self.now["words"]:
        self.distance -= driven  # right before the turn Google leaves the distance out
      else:
        self.distance = None
    elif self.distance is not None:
      self.distance -= driven
    if self.distance is not None and not PASSED < self.distance < FARTHEST:
      self.distance = None
    return self.now | {"distance": None if self.distance is None else max(self.distance, AT_TURN)}
