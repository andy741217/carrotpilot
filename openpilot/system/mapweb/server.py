#!/usr/bin/env python3
"""The drive as a web page for phones on the same network: http://<device ip>:8099

The road in 3D, and beside it the Mapbox map from above. The phone does the drawing, the device sends geometry relative to the car. The road comes
from the offline map alone (road_map.py), nothing of it from the driving model.

With a Mapbox public token in TOKEN_FILE the page shows the Mapbox map, which the phone loads over its own internet connection. Only then, and only
for a page showing that map, the position is sent to the phone.

The page can also choose a route. It asks Mapbox for one itself, and this server writes it to NavDestination: the route
and how much openpilot does with it. selfdrive/navigation/navd.py follows it. In the mode that also turns, the model turns where
the driver, or openpilot by itself, uses the blinker.

The kinds of the other vehicles come from the car's own camera (stock_camera.py), which is read only while a phone shows the page.

The two buttons for the turn signals only make light (selfdrive/car/nav_signal.py): openpilot does not see them as the driver's blinker.
"""
import importlib.util
import ipaddress
import json
import math
import os
import re
import sys
import threading
from html import escape
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from openpilot.selfdrive.car.moving import STEER_TO_CURVE, ground_speed, turn_rate
from openpilot.selfdrive.navigation import google_guide, offline_route
from openpilot.system.mapweb.shadow_log import report as shadow_report
from openpilot.system.mapweb.lane_log import LaneLog
from openpilot.system.mapweb.overtake_recorder import Shelf, load as load_event
from openpilot.system.mapweb.park_guide import ParkGuide
from openpilot.system.mapweb.park_screen import ParkScreen
from openpilot.system.mapweb.road_map import LaneCount, OwnRoad, keep_dashes, markings, repaint, street_lamps, surfaces
from openpilot.system.mapweb.seen_road import Driven, SeenRoad, way as seen_way
from openpilot.system.mapweb.stock_camera import StockCamera
from openpilot.sunnypilot.selfdrive.controls.lib.merge_gap import words as gap_words
from openpilot.system.mapweb.standing import Standing
from openpilot.system.mapweb.traffic import Traffic
from openpilot.system.mapweb.vehicle_types import Recogniser
from openpilot.system.mapweb.spaces import SpacesFeed

PORT = 8099
OFF_ROAD = 1.5  # m, a parked one further than this from the road stands in a yard
RATE = 20.0
MAX_CLIENTS = 8
SERVICES = ["deviceMotion", "carState", "modelV2", "radarTracks", "radarState", "gpsLocationSP", "selfdriveState", "navInstruction", "navRoute",
            "customReservedRawData1", "customReservedRawData2", "liveMapDataSP", "allAround", "tJunction"]
WHEELBASE = 2.9
FROM_AXLE = 3.75  # m from our rear axle to the front bumper
MAX_NOSE = 0.35  # rad
CARS = 8.9  # m that a car behind us is nearer than its rear bumper from our front bumper, see overtake_hint.py
BRAKING = -0.7  # m/s^2: our brake lamps on the page, also when openpilot slows down
SHOW_STATIONARY = False  # radar returns that never moved: guard rails, signs, parked cars
RADAR_ERRORS = ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
PAGE = Path(__file__).with_name("tesla.html")
AROUND_PAGE = Path(__file__).with_name("around.html")  # all radars around the car, in 3D
REPLAY_PAGE = Path(__file__).with_name("replay.html")  # what an overtaking would have met, after the drive
PLAN_PAGE = Path(__file__).with_name("plan.html")  # choosing a destination, in a frame of the other one
THREE_FILE = Path(__file__).with_name("three.min.js")  # three.js r128, MIT license
TOKEN_FILE = Path("/data/ev6_mapbox_token")
PLACES_FILE = Path("/data/ev6_places.json")  # where the driver often goes, kept on the C4 for every phone
MAX_PLACES = 12
POLICY = "default-src 'self' 'unsafe-inline'; img-src data: blob:; worker-src blob:; frame-ancestors 'none'"
MAPBOX_POLICY = "; ".join((
  "default-src 'none'", "script-src 'self' 'unsafe-inline' 'wasm-unsafe-eval' https://api.mapbox.com/mapbox-gl-js/",
  "style-src 'self' 'unsafe-inline' https://api.mapbox.com/mapbox-gl-js/", "worker-src blob:", "img-src data: blob:",
  "connect-src 'self' https://api.mapbox.com https://events.mapbox.com",
  "frame-src 'self'", "frame-ancestors 'self'"))  # the vision page shows the planning of the other page in a frame
CAR_FILE = Path(__file__).with_name("ev6_car.bin")  # 3D model of our own car, credits in ev6_car.txt
OTHER_CAR_FILE = Path("/data/ev6_other_car.bin")  # the driver's own models for the other vehicles on the vision page, not part of openpilot
MAX_CAR = 1_500_000
MAX_BODY = 4_000_000  # bytes, a route across the island has about a tenth of this
SHORT_LINKS = ("maps.app.goo.gl", "goo.gl")


def load(name):
  """The scene modules are shared with the UI, whose package would open a window on import."""
  path = Path(__file__).resolve().parents[2] / "selfdrive/ui/mici/onroad" / f"{name}.py"
  spec = importlib.util.spec_from_file_location(f"mapweb_{name}", path)
  module = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = module
  spec.loader.exec_module(module)
  return module


tiles, scene = load("map_tiles"), load("map_scene")


def mapbox_token():
  """Public tokens only: every phone that opens the page gets to see it."""
  try:
    token = TOKEN_FILE.read_text().strip()
  except (OSError, ValueError):
    return None
  return token if re.fullmatch(r"pk\.[A-Za-z0-9._-]{20,300}", token) else None


def rounded(values, digits=2):
  return [round(float(v), digits) for v in values]


def junction_words(j):
  """What junction_control.py sees at the next junction, or None"""
  who = {"left": "左邊", "right": "右邊", "ahead": "對向"}.get(j.side, "")
  view = f"看得到 {j.view:.0f} 公尺" + (f"，還缺 {j.extra:.1f} 秒" if j.extra > 0.05 else "") if math.isfinite(j.view) else ""
  if j.state == "yield":
    return [f"{who}來車 {max(j.arrives, 0.0):.1f} 秒", view]
  if j.state == "late":
    return [f"{who}來車，可能來不及停", "請自己煞車"]
  if j.state == "hold":
    return ["路口，請看左右", "，".join(filter(None, (view, "確認沒車再踩油門")))]
  if j.state in ("slow", "look") and j.edge < 60.0:
    return [f"路口 {max(j.edge, 0.0):.0f} 公尺", view]
  return None


def dumps(value) -> bytes:
  return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


def number(value, low, high):
  if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
    raise ValueError("number")
  return value


def text(value, longest=200):
  return value[:longest] if isinstance(value, str) else ""


def clean_banner(part):
  return {key: text(part.get(key)) for key in ("text", "type", "modifier")}


def clean_route(data) -> dict:
  """What navd needs of the route that the phone sent, everything checked. Raises when something is off."""
  steps = []
  for step in data["steps"]:
    line = [[number(lon, -180, 180), number(lat, -90, 90)] for lon, lat in step["geometry"]["coordinates"]]
    if len(line) < 2:
      raise ValueError("step without a line")
    banners = [{"distanceAlongGeometry": number(b["distanceAlongGeometry"], 0, 1e7), "primary": clean_banner(b["primary"]),
                "secondary": clean_banner(b["secondary"]) if b.get("secondary") else None} for b in step["bannerInstructions"]]
    steps.append({"distance": number(step["distance"], 0, 1e7), "duration": number(step["duration"], 0, 1e7), "geometry": {"coordinates": line},
                  "bannerInstructions": banners, "maneuver": {key: text((step.get("maneuver") or {}).get(key), 40) for key in ("type", "modifier")}})
  if not steps:
    raise ValueError("empty route")
  return {"id": time.monotonic_ns(), "name": text(data.get("name"), 80), "assist": clean_assist(data), "steps": steps, "offline": data.get("offline") is True,
          "longitude": number(data["longitude"], -180, 180), "latitude": number(data["latitude"], -90, 90)}


def clean_assist(data) -> int:
  assist = data["assist"]
  if assist not in (0, 1, 2) or isinstance(assist, bool):
    raise ValueError("assist")
  return int(assist)


def check_car(data):
  """Raises unless this is a file like ev6_car.bin: a phone would draw nonsense, or nothing"""
  if len(data) < 60 or data[:4] != b"CAR1":
    raise ValueError("not a car")
  vertices, indices = (int.from_bytes(data[i:i + 4], "little") for i in (4, 8))
  size = 2 if vertices <= 65535 else 4
  if not vertices or not indices or indices % 3 or len(data) != 60 + 16 * vertices + size * indices:
    raise ValueError("size")
  if max(memoryview(data[60 + 16 * vertices:]).cast("H" if size == 2 else "I")) >= vertices:
    raise ValueError("index")


def check_cars(data):
  """One car as above, or several with who made them: "CAR2", the length of the JSON, {"models": [{kind, name, credit, scale, bytes}]}, the cars"""
  if data[:4] != b"CAR2":
    check_car(data)
    return
  start = 8 + int.from_bytes(data[4:8], "little")
  if not 8 < start < 8 + 4000:
    raise ValueError("head")
  models = json.loads(data[8:start])["models"]
  if not 0 < len(models) <= 2 or len({m["kind"] for m in models}) != len(models):
    raise ValueError("models")
  for m in models:
    if m["kind"] not in ("car", "large") or not all(isinstance(m[k], str) and len(m[k]) <= 300 for k in ("name", "credit")):
      raise ValueError("model")
    number(m["scale"], 0.2, 5)
    size = int(number(m["bytes"], 60, MAX_CAR))
    check_car(data[start:start + size])
    start += size
  if start != len(data):
    raise ValueError("size")


def keep_car(data):
  """Empty: back to the plain car"""
  if not data:
    OTHER_CAR_FILE.unlink(missing_ok=True)
    return
  check_cars(data)
  new = OTHER_CAR_FILE.with_suffix(".new")
  new.write_bytes(data)
  os.replace(new, OTHER_CAR_FILE)


class NoRedirect(urllib.request.HTTPRedirectHandler):
  def redirect_request(self, *args):
    return None


def follow_link(url) -> str:
  """Where a short Google Maps link leads. Only the address is read, the page finds the coordinates in it."""
  parts = urllib.parse.urlsplit(text(url, 500))
  if parts.scheme != "https" or parts.netloc not in SHORT_LINKS:
    raise ValueError("not a short map link")
  try:
    urllib.request.build_opener(NoRedirect).open(urllib.request.Request(url, method="GET"), timeout=6).close()
  except urllib.error.HTTPError as e:
    return e.headers.get("Location") or ""
  return ""


class DrvStatus:
  """What the ADAS unit (DRV) says of its own LFA and HDA. The HDA test firmware of the red panda (panda-nav-test, board/nav_highway.h) repeats it
  twice a second, because we never hear the unit itself. Nothing is shown without that firmware."""
  ADDRESS = 0x18DAF1E6
  RAW = ADDRESS.to_bytes(4, "little")
  FRESH = 2.0  # s
  # What it would do itself while openpilot drives: its LFA, SCC_CONTROL and LFAHDA_CLUSTER, which the red panda holds back and repeats under
  # these addresses
  STEER, SPEED, LAMPS = 0x18DAF1E7, 0x18DAF1E8, 0x18DAF1E9
  OWN = {STEER: 16, SPEED: 32, LAMPS: 16}
  OWN_RAW = {a: a.to_bytes(4, "little") for a in OWN}
  OWN_EVERY, OWN_FRESH = 0.2, 1.0  # s

  def __init__(self):
    self.t, self.data = -math.inf, b""
    self.own = {address: (-math.inf, 0) for address in self.OWN}
    self.last = -math.inf

  def message(self, raw):
    """One serialized `can` event, dropped unread when no address is in it that we wait for"""
    if self.RAW not in raw and not any(self.OWN_RAW[a] in raw and self.last - t >= self.OWN_EVERY for a, (t, _) in self.own.items()):
      self.last += 0.01  # 100 events a second
      return
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    self.last = event.logMonoTime / 1e9
    for frame in event.can:
      if frame.address == self.ADDRESS and frame.src == 0:
        self.frame(self.last, bytes(frame.dat))
      elif frame.src == 0 and self.OWN.get(frame.address) == len(frame.dat):
        self.own[frame.address] = self.last, int.from_bytes(bytes(frame.dat), "little")

  def would(self, now) -> dict:
    """steer: raw torque as ours, positive to the left, or None while it does not steer. accel in m/s^2, lead in m. hands: 1 it wants them on
    the wheel, 2 with a sound, 3 it has switched its HDA off. The car's cluster shows openpilot's message instead of this one"""
    out = {}
    (t, steer), (u, speed), (w, lamps) = self.own[self.STEER], self.own[self.SPEED], self.own[self.LAMPS]
    if 0 <= now - t < self.OWN_FRESH:
      out["steer"] = (steer >> 41 & 0x7FF) - 1024 if steer >> 52 & 1 else None
    if 0 <= now - u < self.OWN_FRESH:
      lead = (speed >> 24 & 0x7FF) / 10
      out["accel"] = round((speed >> 128 & 0x7FF) / 100 - 10.23, 1) if speed >> 68 & 7 in (1, 2) else None
      out["lead"] = round(lead) if 0 < lead < 204 else None
    if 0 <= now - w < self.OWN_FRESH:
      hands = 3 if lamps >> 51 & 7 == 2 else {5: 1, 6: 2}.get(lamps >> 32 & 7)
      if hands:
        out["hands"] = hands
    return out

  def frame(self, t, data):
    if len(data) == 8 and data[:1] == b"N":
      self.t, self.data = t, data

  def show(self, now) -> dict | None:
    if not 0 <= now - self.t < self.FRESH:
      return None
    d = self.data
    out = {"map": d[1] & 1, "lfa": d[1] >> 1 & 3, "hda": d[2], "count": d[3], "cruise": int(d[4] & 7 in (1, 2)), "presses": d[4] >> 4,
           "cars": (d[5] & 15).bit_count()}
    if d[5] >> 4 == 1:  # the firmware that tries one made-up map after the other
      out["trial"] = [d[7], d[6]]
    return out | self.would(now)


class Ultrasonic:
  """The six ultrasonic zones that the parking computer sends for the car's own display, 0x165. The body's CAN is on bus 0 or 1, by the way it is
  wired. A zone has no distance, only a level: 1 about 61-120 cm, 2 about 31-60 cm, 3 within 30 cm. The outer zones start at 2. Checked with the
  way driven towards obstacles; above 10 km/h the car switches the sensors off"""
  ADDRESS = 0x165
  RAW = ADDRESS.to_bytes(4, "little")
  EVERY, FRESH = 0.1, 0.5  # s
  STARTS = (40, 43, 48, 51, 56, 59)  # bits: front left, middle, right, rear left, middle, right

  def __init__(self):
    self.t, self.levels = -math.inf, [0] * 6
    self.wait = 0

  def message(self, raw):
    """One serialized `can` event, 100 a second"""
    self.wait -= 1
    if self.wait > 0 or self.RAW not in raw:
      return
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    for frame in event.can:
      if frame.address == self.ADDRESS and frame.src in (0, 1) and len(frame.dat) == 24:
        self.frame(event.logMonoTime / 1e9, bytes(frame.dat))
        self.wait = round(self.EVERY * 100)

  def frame(self, t, data):
    bits = int.from_bytes(data, "little")
    levels = [bits >> start & 7 for start in self.STARTS]
    self.t, self.levels = t, [level if level < 4 else 0 for level in levels]

  def show(self, now) -> list | None:
    return self.levels if 0 <= now - self.t < self.FRESH and any(self.levels) else None


class AutoPark:
  """What the parking computer does while the car parks by itself: 0x16A says the gear and whether to go, 0x165 the steering wheel. Read only.
  Decoded from two parkings, see SPAS1 and SPAS2 in the DBC. With openpilot switched off carState is all zeros and the body's CAN is on bus 1, not
  0: the gear and the steering wheel come from here then, 0x35 and 0x125"""
  STEER, DRIVE, PEDAL, WHEEL = 0x165, 0x16A, 0x35, 0x125
  SIZES = {STEER: 24, DRIVE: 32, PEDAL: 32, WHEEL: 16}
  RAW = {a: a.to_bytes(4, "little") for a in SIZES}
  EVERY, FRESH = 0.1, 0.5  # s
  STATES = {4: "ask", 5: "on", 7: "end"}
  LOOKS = {128: "search", 129: "found", 130: "found", 1: "found"}  # its message in standby, once the button was pressed in D
  SAYS = {130: "stop", 1: "press", 26: "brake"}  # what it waits for, by what followed: stop here, keep the button pressed, brake off
  WAYS = {13: "D", 14: "R"}  # its message all the way ahead or back. The gear that it asks for is there for a moment only

  def __init__(self):
    self.seen = {a: (-math.inf, 0) for a in self.SIZES}
    self.wait = dict.fromkeys(self.SIZES, 0)
    self.bus = 0

  def message(self, raw):
    """One serialized `can` event, 100 a second"""
    due = []
    for address in self.SIZES:
      self.wait[address] -= 1
      if self.wait[address] <= 0 and self.RAW[address] in raw:
        due.append(address)
    if not due:
      return
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    for frame in event.can:
      if frame.address in due and frame.src in (0, 1) and len(frame.dat) == self.SIZES[frame.address]:
        self.frame(event.logMonoTime / 1e9, frame.address, bytes(frame.dat))
        self.wait[frame.address] = round(self.EVERY * 100)
        self.bus = frame.src

  def car(self, now) -> tuple[bool, float] | None:
    """In reverse, and the steering wheel in degrees, positive to the left. None while carState has them"""
    (t, pedal), (u, wheel) = self.seen[self.PEDAL], self.seen[self.WHEEL]
    if self.bus != 1 or not (0 <= now - t < self.FRESH and 0 <= now - u < self.FRESH):
      return None
    angle = wheel >> 24 & 0xFFFF
    return pedal >> 192 & 7 == 7, (angle - (angle >> 15 << 16)) / 10

  def frame(self, t, address, data):
    self.seen[address] = t, int.from_bytes(data, "little")

  def show(self, now) -> dict | None:
    """state, the way it goes as D or R, go or stop, and the steering wheel in degrees, positive to the left as our own"""
    (t, steer), (u, drive) = self.seen[self.STEER], self.seen[self.DRIVE]
    state = self.STATES.get(drive >> 120 & 7)
    if state is None and drive >> 124 & 1:
      state = self.LOOKS.get(drive >> 56 & 255)
    if not 0 <= now - u < self.FRESH or state is None:
      return None
    out = {"state": state, "gear": self.WAYS.get(drive >> 56 & 255), "stop": int(drive >> 144 & 7 != 0)}
    says = self.SAYS.get(drive >> 56 & 255)
    if says:
      out["says"] = says
    if 0 <= now - t < self.FRESH and steer >> 90 & 7 == 5:
      angle = steer >> 96 & 0xFFFF
      out["wheel"] = round((angle - (angle >> 15 << 16)) / 10)
    return out


class ParkButton:
  """The button on the phone that lets the car creep ahead to a parking space, see controls/lib/park_search.py. What it sends is only a wish: the
  planner decides, and stops the car when this falls silent"""
  HEARD = 2.5  # s, the page says once a second that it is still there
  FAST = 25 / 3.6
  FAR = 75.0  # m

  def __init__(self):
    self.id, self.heard, self.on = 0, -math.inf, False
    self.why = None  # it stopped

  def press(self, data) -> dict:
    now = time.monotonic()
    if "repeat" in data:
      if self.on and data["repeat"] == self.id:
        self.heard = now
        return {"id": self.id}
      return {"id": 0}
    if not isinstance(data["on"], bool):
      raise ValueError("on")
    if data["on"]:
      self.id = max(self.id + 1, int(now * 10) & 0x7FFFFFFF)  # also another one after a restart of this server
      self.heard, self.why, self.on = now, None, True
      return {"id": self.id}
    if self.on:
      self.why = self.why or "button"
    return {"id": 0}

  def update(self, now, cs, engaged, go, blocked, way=0.0) -> dict | None:
    """What to show, None when it is off. After a stop it stays until the driver takes over"""
    if self.on and (cs is None or not engaged or cs.gasPressed or self.why is None and cs.vEgo > self.FAST):
      self.on = False
    if not self.on:
      return None
    if self.why is None:
      here = go is not None and go < (0.15 if cs.vEgo > 0.05 else 0.7)  # the planner starts to stop a little before it
      self.why = "blocked" if blocked else "lost" if now - self.heard > self.HEARD else "here" if here else "far" if way > self.FAR else None
    return {"id": self.id, "stop": self.why, "go": None if go is None else round(go, 1)}


class RoadMatch:
  """Online beam search over directed projections in a local road tile."""
  def __init__(self):
    self.roads = None
    self.beam = []
    self.last = 0.
    self.offset = np.zeros(2)

  def prepare(self, roads):
    self.__init__()
    self.roads = roads
    if not roads.spans:
      return
    idx = np.concatenate([np.arange(a, b-1) for a, b in roads.spans])
    self.start = roads.center[idx]
    edge = roads.center[idx+1] - self.start
    self.length = np.linalg.norm(edge, axis=1)
    self.axis = edge / np.maximum(self.length[:, None], 1e-6)
    flags = np.zeros(len(roads.center), dtype=bool)
    for (a,b), kind in zip(roads.spans, roads.kinds):
      flags[a:b] = kind[2]
    self.oneway = flags[idx]
    self.width = roads.half[idx]

  def correction(self, roads, pos, heading, speed, now):
    if roads is not self.roads:
      self.prepare(roads)
    if not roads.spans or speed < 0.5 or now-self.last < .18:
      return self.offset
    dt = now-self.last
    self.last = now
    if dt > 1.:
      self.beam = []
    forward = np.array([math.sin(heading), math.cos(heading)])
    t = np.clip(np.sum((pos-self.start)*self.axis, axis=1), 0, self.length)
    points = self.start + t[:, None]*self.axis
    d2 = np.sum((points-pos)**2, axis=1)
    dot = np.sum(self.axis*forward, axis=1)
    align = np.where(self.oneway, dot, abs(dot))
    ids = np.flatnonzero((self.length > .1) & (d2 < 225) & (align > .72))
    costs = d2/32 + 12*(1-align)
    candidates = []
    for i in ids[np.argsort(costs[ids])[:24]]:
      direction = self.axis[i] * (1 if dot[i] >= 0 else -1)
      q = points[i]
      # Compare projected displacement with distance travelled and change of course.
      transition = min((.85*score + np.sum((q-prev-speed*dt*(axis+direction)/2)**2)/12
                        for score, prev, axis, _ in self.beam), default=0.)
      candidates.append((costs[i]+transition, q, direction, i))
    candidates.sort(key=lambda item: item[0])
    self.beam = []
    goal = np.zeros(2)
    if candidates:
      best, q, axis, i = candidates[0]
      for score, p, tangent, j in candidates:
        if all(np.linalg.norm(p-other) > 1.5 for _,other,_,_ in self.beam):
          self.beam.append((score-best, p, tangent, j))
          if len(self.beam) == 6:
            break
      ambiguous = any(score < .8 and np.linalg.norm(p-q) > 3 for score,p,_,_ in self.beam)
      # Preserve room for lane choice. Never pull a vehicle along a road to a dead end.
      if not ambiguous and best < 6 and abs((q-pos) @ axis) < .5:
        distance = math.sqrt(d2[i])
        room = max(0., float(self.width[i])-1.7)
        goal = (q-pos) * min(1., max(0., distance-room)/max(distance,.01), 6/max(distance,.01))
    self.offset += .35*(goal-self.offset)
    return self.offset


class PhonePose:
  """Display EKF: east, north, clockwise course, speed, gyro bias (SI units)."""
  def __init__(self):
    self.x = None
    self.match = RoadMatch()
    self.last = self.accepted = self.stamp = -math.inf

  def observe(self, index, value, sigma):
    residual = value-self.x[index]
    if index == 2:
      residual = math.remainder(residual, math.tau)
    col = self.P[:, index].copy()
    gain = col/(self.P[index,index]+sigma**2)
    self.x += gain*residual
    self.P -= np.outer(gain, col)
    self.P = (self.P+self.P.T)*.5

  def update(self, gps, stamp, now, speed, motion):
    age = max(0., now-stamp)
    fix = scene.road_pose(gps, 0.) if gps is not None and age <= 1.2 else None
    dt = now-self.last
    self.last = now
    if not math.isfinite(speed) or speed < -.1:
      self.__init__()
      return None
    if fix is not None:
      lat, lon, angle = fix
      sigma = max(1.5, float(gps.horizontalAccuracy))
      course_std = math.radians(max(3., float(gps.bearingAccuracyDeg)))
    if self.x is None or not 0 < dt <= .5 or now-self.accepted > 2.:
      self.match = RoadMatch()
      self.x = None
      if fix is None:
        return None
      self.origin = np.array([lon, lat])
      self.scale = math.radians(1)*scene.EARTH*np.array([math.cos(math.radians(lat)), 1.])
      if self.scale[0] < 1:
        return None
      d = speed*age if speed > .25 else 0.
      self.x = np.array([d*math.sin(angle), d*math.cos(angle), angle, speed, 0.])
      self.P = np.diag([sigma**2, sigma**2, 1. if speed < 2 else course_std**2, .25, .02**2])
      self.stamp = self.accepted = stamp
    else:
      gyro = motion.angularVelocityDevice if motion is not None and motion.sensorsOK and motion.inputsOK else None
      valid = gyro is not None and gyro.valid and abs(gyro.z) < 2 and 0 <= gyro.zStd < .3
      if speed <= .25:
        self.x[3] = 0.
        if valid and abs(gyro.z) < .05:
          saved = self.x[:4].copy()
          self.observe(4, gyro.z, .015)
          self.x[:4] = saved
      else:
        self.P[3,3] += 4*dt
        self.observe(3, speed, .15)
        yaw = (gyro.z-self.x[4])*dt if valid else 0.
        mid = self.x[2]+yaw/2
        unit = np.array([math.sin(mid), math.cos(mid)])
        d = dt*self.x[3]
        F = np.eye(5)
        F[:2,2] = d*np.array([unit[1], -unit[0]])
        F[:2,3] = dt*unit
        if valid:
          F[2,4] = -dt
          F[:2,4] = -dt/2*F[:2,2]
        self.x[:2] += d*unit
        self.x[2] += yaw
        noise = max(.035, gyro.zStd) if valid else .4
        self.P = F @ self.P @ F.T + dt*np.diag([.4,.4,noise**2,0.,.00001])
      if fix is not None and stamp > self.stamp:
        self.stamp = stamp
        z = (np.array([lon,lat])-self.origin)*self.scale
        z += age*speed*np.array([math.sin(angle),math.cos(angle)])
        err = z-self.x[:2]
        if err @ err < 25*(sigma**2+max(self.P[0,0],self.P[1,1])):
          self.accepted = stamp
          if speed > .25:
            self.observe(0, z[0], sigma)
            self.observe(1, z[1], sigma)
            if speed > 1.5:
              self.observe(2, angle, max(course_std, .35/speed))
      self.x[4] = np.clip(self.x[4], -.08, .08)
    lon, lat = self.origin+self.x[:2]/self.scale
    return float(lat), float(lon), float(self.x[2] % math.tau)

  def matched(self, roads, pose, speed, now):
    lat, lon, heading = pose
    scale = math.radians(1)*scene.EARTH*np.array([math.cos(math.radians(roads.lat)), 1.])
    pos = np.array([lon-roads.lon, lat-roads.lat])*scale
    dx, dy = self.match.correction(roads, pos, heading, speed, now)/scale
    return float(lat+dy), float(lon+dx), heading


FLOW = 3.0                 # s ahead. Two minutes on a motorway (2027-01-01): half of them were within 0.2 m after 1 s and 1.1 m after 3 s, 9 of 10 within 0.6 and 3.2 m
FLOW_FROM, FLOW_MOST = 3.0, 60.0  # m in FLOW that are worth showing, and the most
NEXT_LANE = 1.7, 5.4       # m to the side of the lanes beside ours
ARRIVES = -9.0             # m ahead to its nearer end: from there on it is beside us


def flow(found, vehicles, v_ego) -> list:
  """Where the moving vehicles go within FLOW seconds as we see it, when nobody changes his speed: [m, 1 when it comes up beside us from behind in a lane
  next to ours], or None. Only along our way: to the side nothing better is known than that they stay in their lane. For the eyes only"""
  faster = {k.number: k.ahead - v_ego for k in vehicles}
  out = []
  for q in found:
    way = faster.get(q[0], 0.0) * FLOW
    if q[5] or not math.isfinite(way) or abs(way) < FLOW_FROM:
      out.append(None)
    else:
      comes = way > 0.0 and q[1] < ARRIVES < q[1] + way and NEXT_LANE[0] < abs(q[2]) < NEXT_LANE[1]
      out.append([round(min(max(way, -FLOW_MOST), FLOW_MOST), 1), int(comes)])
  return out


class RadarPicture:
  """For the page with all radars: the vehicles of allAround, and what stands right beside our front, by the scan of the corner radars"""
  def __init__(self):
    self.way = {}  # side -> how far we had driven at the last scan that was sent

  def show(self, sm, spaces, now) -> bytes:
    if not sm.seen["allAround"] or now - sm.logMonoTime["allAround"] / 1e9 > 0.5 or not sm.seen["carState"]:
      return b""
    around, cs = sm["allAround"], sm["carState"]
    cars = [[v.number, round(v.x, 1), round(v.y, 1), round(v.ahead, 1), round(v.left, 1), v.sources, v.kind, round(v.length, 1), int(v.sure)]
            for v in around.vehicles if math.isfinite(v.x + v.y + v.ahead + v.left + v.length)]
    return dumps({"v": round(cs.vEgo, 2), "turn": round(turn_rate(cs.vEgo, cs.steeringAngleDeg), 4), "cars": cars, "dots": self.dots(spaces),
                  "on": int(around.front) | int(around.corner) << 1 | int(around.camera) << 2})

  def dots(self, spaces) -> list:
    """Of the scans since the last time, from our front bumper"""
    out = []
    c, s = math.cos(spaces.heading), math.sin(spaces.heading)
    for side in (1, -1):
      scan = next((q for q in reversed(spaces.scans) if q[1] == side), None)
      if scan is None or self.way.get(side) == scan[0]:
        continue
      self.way[side] = scan[0]
      for x, y in scan[4]:
        dx, dy = x - spaces.x, y - spaces.y
        out.append([round(float(dx * c + dy * s) - FROM_AXLE, 1), round(float(dy * c - dx * s), 1)])
    return out


class Snapshot:
  """Turns the latest messages into what the page draws."""
  def __init__(self, map_root, camera_to_bumper, metric, log=lambda message: None):
    self.log = log
    self.camera = None  # the car's own camera, while a phone shows what it sees
    self.camera_failed = False
    self.drv = DrvStatus()
    self.ultrasonic = Ultrasonic()
    self.auto_park = AutoPark()
    self.spaces = SpacesFeed()
    self.radars = RadarPicture()
    self.space_t, self.space = -math.inf, None
    self.park_button, self.park_order, self.park_press = ParkButton(), None, 0
    self.guide, self.screen = ParkGuide(), ParkScreen()
    self.park_way = 0.0
    self.recogniser = None  # what the picture of the C4 shows, see vehicle_types.py
    self.loader = tiles.RoadLoader(Path(map_root) / "offline", log)
    self.phone_pose = PhonePose()
    self.own = OwnRoad(tiles.LANE, scene.GPS_TO_BUMPER)
    self.filter = scene.VehicleFilter()
    self.headings = scene.Headings()
    self.brakes = Brakes()
    self.traffic = Traffic()
    self.standing, self.standing_failed = Standing(), False
    self.seen_road, self.driven, self.ground, self.map_road = SeenRoad(), Driven(), 0, True
    self.params, self.asked = None, -math.inf
    self.gap_on = True
    self.lane_log = None  # keeps what the car sees of the lanes, by place
    self.camera_to_bumper = camera_to_bumper
    self.metric = metric
    self.roads, self.marks = None, []
    self.lanes = LaneCount(tiles.LANE, tiles.half_width)
    self.roads_id = 0
    self.roads_json = b""
    self.geo_json = b""
    self.route = []
    self.route_id = 0
    self.route_json = b""
    self.last = 0.0

  def park(self, cs, now, search=None) -> dict | None:
    """The small picture in reverse and while the car parks by itself, with the way that it goes with the wheel as it is"""
    auto, car = self.auto_park.show(now), self.auto_park.car(now)
    if search is not None and (auto is None or auto["state"] == "search"):  # ours, with the car's own search running along or not
      auto = {"state": "creep", "gear": None, "stop": int(search["stop"] is not None)} | ({"why": search["stop"]} if search["stop"] else {})
    if car is None and cs is not None:
      car = str(getattr(cs, "gearShifter", "")) == "reverse", cs.steeringAngleDeg
    if car is None or not (car[0] or auto is not None):
      return None
    reverse, wheel = car
    if auto is not None and auto["state"] in ("search", "found", "creep"):  # the free spaces that the radars see
      if now - self.space_t > 0.4:
        self.space_t, self.space = now, self.spaces.spaces.show(search and search["go"])
      if self.space is not None:
        auto["row"] = self.space
    bend = math.tan(WHEELBASE * STEER_TO_CURVE * wheel) / WHEELBASE
    return {"reverse": int(reverse), "bend": round(bend, 4), "wheel": round(wheel)} | ({"auto": auto} if auto is not None else {})

  def lane(self, model, now, speed):
    """m from us to the middle of our lane, to the left: only to lay the map right, GPS is some metres wrong. The car's own camera goes first"""
    try:
      left, right = self.camera.lines(now, speed) if self.camera is not None else (None, None)
    except Exception:  # what it says of the vehicles fails too then, and says so
      left = right = None
    if left and right:
      sides = [float(np.interp(0.0, *line)) for line in (left, right)]
    elif model is not None and len(model.laneLines) == 4 and min(list(model.laneLineProbs)[1:3], default=0.0) > 0.5 and len(model.laneLines[1].y):
      sides = [-float(model.laneLines[i].y[0]) for i in (1, 2)]
    else:
      return None
    return sum(sides) / 2 if 2.2 < sides[0] - sides[1] < 4.8 and sides[0] > -1.0 and sides[1] < 1.0 else None

  @staticmethod
  def sides(model, paint):
    """What tells how many lanes our road has, see LaneCount"""
    if model is None or len(model.laneLines) != 4 or len(model.roadEdges) != 2:
      return None
    first = lambda curves, sure, i: -float(curves[i].y[0]) if sure and len(curves[i].y) else None  # noqa: E731
    lines = [first(model.laneLines, model.laneLineProbs[i] > 0.5, i) for i in (1, 2)]
    edges = [first(model.roadEdges, model.roadEdgeStds[i] < 1.0, i) for i in (0, 1)]
    return lines, edges, paint, [first(model.laneLines, model.laneLineProbs[i] > 0.5, i) for i in (0, 3)]

  @staticmethod
  def edge(model):
    """m to the right edge of the road, which tells how many lanes are to our right. Also only to lay the map right"""
    edges, sure = getattr(model, "roadEdges", ()), getattr(model, "roadEdgeStds", ())
    if len(edges) != 2 or len(sure) != 2 or not len(edges[1].y) or not sure[1] < 1.2:
      return None
    right = float(edges[1].y[0])
    return right if 1.0 < right < 20.0 else None

  def recognise(self, kinds, now):
    """What the picture shows goes before what the car's own camera measures, which is silent by day"""
    if self.recogniser is None:
      return
    if not self.recogniser.on:
      kinds.forget_pictures()
    while self.recogniser.results:
      kinds.result(*self.recogniser.results.popleft())
    self.recogniser.tell(kinds.unknown(), now)

  def navigation(self, sm, fresh):
    """The next maneuver, and the line of the route whenever it changes."""
    if sm.seen["navRoute"]:
      route = [[round(c.longitude, 6), round(c.latitude, 6)] for c in sm["navRoute"].coordinates] if sm.updated["navRoute"] else self.route
      if route != self.route:
        self.route = route
        self.route_id += 1
        self.route_json = dumps(route)
    nav = fresh("navInstruction")
    if nav is None:
      return None
    return [round(nav.maneuverDistance), nav.maneuverType, nav.maneuverModifier,
            turn_text(nav.maneuverType, nav.maneuverModifier, nav.maneuverPrimaryText), round(nav.distanceRemaining),
            round(nav.timeRemaining)]

  def update(self, sm, now) -> bytes:
    """now: monotonic seconds, the clock of logMonoTime."""
    dt, self.last = min(max(now - self.last, 0.0), 0.2), now
    self.geo_json = b""

    def fresh(name):
      return sm[name] if sm.seen[name] and sm.alive[name] and sm.valid[name] else None

    def age(name):
      return now - sm.logMonoTime[name] / 1e9

    out = {"notes": [], "metric": self.metric, "vehicles": [], "returns": [], "path": None, "pose": None, "blind": [0, 0]}
    cs, model, radar = fresh("carState"), fresh("modelV2"), fresh("radarTracks")
    out["live"] = cs is not None
    near = self.ultrasonic.show(now)
    if near is not None:
      out["near"] = near
    state = fresh("selfdriveState")
    engaged = state is not None and state.enabled
    if self.park_button.id != self.park_press:
      self.park_press, self.spaces.spaces.mark, self.park_way = self.park_button.id, None, self.spaces.spaces.way
    go = self.spaces.spaces.ahead() if self.park_button.on else None
    search = self.park_button.update(now, cs, engaged, go, near is not None and max(near[:3]) >= 2,
                                     self.spaces.spaces.way - self.park_way)
    if search is None:
      self.spaces.spaces.mark = None
    self.park_order = search and {"session": search["id"], "stop": search["stop"] is not None, "hasMark": go is not None, "mark": go or 0.0}
    gear = {"drive": "D", "reverse": "R"}.get(str(getattr(cs, "gearShifter", "")), "")
    guide, order = self.guide.update(now, self.spaces.spaces, gear, self.spaces.wheel, self.spaces.speed, cs is not None and not engaged)
    self.park_order = order or self.park_order
    self.screen.show(guide, now)
    if guide is not None:
      out["guide"] = guide
    park = self.park(cs, now, search) if guide is None else None
    if park is not None:
      out["park"] = park
    if cs is None:  # also with openpilot switched off, as for a parking by the car itself: the small picture is all that there is then
      return dumps(out)

    here = fresh("liveMapDataSP")
    out["road"] = str(here.roadName)[:40] if here is not None else ""
    out["nav"] = self.navigation(sm, fresh)
    own = fresh("customReservedRawData1")  # the side that openpilot signals by itself for the route
    out["signal"] = bytes(own).decode() if own and age("customReservedRawData1") < 1.0 else ""

    scale = 3.6 if self.metric else 2.2369363
    out["speed"] = round(max(0.0, cs.vEgoCluster or cs.vEgo) * scale)
    out["set"] = round(cs.vCruiseCluster * (1 if self.metric else 0.621371)) if 0 < cs.vCruiseCluster < 255 else None
    state = fresh("selfdriveState")
    out["engaged"] = bool(state is not None and state.enabled)
    out["alert"] = [state.alertText1, state.alertText2] if state is not None and str(state.alertStatus) != "normal" else None
    if out["alert"] and str(getattr(state, "alertType", "")).startswith("overtakeLeft"):
      out["alert"] = ["左側可超車", ""]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("crossTraffic"):
      out["alert"] = ["左邊有車過來" if "Left" in str(state.alertType) else "右邊有車過來", "會從我們前面橫過"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("overtakeStopped"):
      out["alert"] = ["取消換車道", "留在原車道"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("overtakeWatch"):
      out["alert"] = ["注意左側來車", "已經跨線，準備自己接手"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("overtaking"):
      out["alert"] = ["準備向左超車", "請看左後方，撥燈桿或踩煞車取消"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("laneChangeRearCar"):
      out["alert"] = ["後方有車接近", "先不變換車道，車過了再換"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("junctionWait"):
      out["alert"] = ["路口，請看左右", "確認沒車再踩油門"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("mergeWait"):
      out["alert"] = ["右後有車接近" if "Right" in str(state.alertType) else "左後有車接近", "先讓它過"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith("scooter"):
      out["alert"] = [("左" if "Left" in str(state.alertType) else "右") + "邊有車鑽過來", "先讓它過"]
    elif out["alert"] and str(getattr(state, "alertType", "")).startswith(("laneGuard", "sideGuard")):
      left = "Left" in str(state.alertType)
      out["alert"] = [("左" if left else "右") + ("側太近" if str(state.alertType).startswith("side") else "偏離車道"), "方向盤往" + ("右" if left else "左") + "帶回來"]
    junction = fresh("tJunction") if 0.0 <= age("tJunction") < 0.5 else None
    if junction is not None and junction.on and (out["alert"] is None or out["alert"][0].startswith("路口")):
      out["alert"] = junction_words(junction) or out["alert"]
    self.next_gap(out, fresh("allAround") if 0.0 <= age("allAround") < 0.5 else None, now)
    out["blind"] = [int(cs.leftBlindspot), int(cs.rightBlindspot)]

    # Our own nose points where the front wheels go, not while standing with the wheel turned
    nose = math.atan(WHEELBASE * STEER_TO_CURVE * cs.steeringAngleDeg) * min(max(cs.vEgo, 0.0) / 2.0, 1.0)
    out["nose"] = round(min(max(nose, -MAX_NOSE), MAX_NOSE), 3)

    drv = self.drv.show(now)
    if drv is not None:
      out["drv"] = drv

    out["lamps"] = [int(cs.brakePressed or cs.aEgo < BRAKING), int(cs.leftBlinker), int(cs.rightBlinker)]
    signals = fresh("customReservedRawData2")
    if signals and age("customReservedRawData2") < 1.0:
      out["signals"] = json.loads(bytes(signals))
      out["lamps"][1:] = [a | b for a, b in zip(out["lamps"][1:], out["signals"]["lamps"], strict=True)]  # carState leaves out ours

    # the page draws none of it, it only tells which way the vehicles ahead of us point in a bend
    path = None if model is None else scene.clip_curve(model.position.x, model.position.y, self.camera_to_bumper, 100.0)

    if radar is not None and any(getattr(radar.errors, key) for key in RADAR_ERRORS):
      radar = None
    if radar is None:
      out["notes"].append("RADAR OFF")
    points = []
    if radar is not None:
      both = {(str(p.radarSource), p.trackId): p for group in (radar.points, radar.displayPoints) for p in group}
      points = [p for p in both.values() if math.isfinite(p.dRel) and math.isfinite(p.yRel) and p.dRel > -60.0]
    leads, tracks, rs = [], [(p.dRel, p.yRel, p.vRel) for p in points], fresh("radarState")
    if rs is not None:
      leads = [(lead.dRel, lead.yRel) for lead in (rs.leadOne, rs.leadTwo) if lead.present and (lead.radar or lead.modelProb > 0.5)]
      tracks += [(lead.dRel, lead.yRel, lead.vRel) for lead in (rs.leadOne, rs.leadTwo) if (lead.dRel, lead.yRel) in leads]
      if len(leads) == 2 and abs(leads[0][0] - leads[1][0]) < 3.0:
        leads.pop()
    turn = turn_rate(cs.vEgo, cs.steeringAngleDeg)
    if out["alert"] and out["alert"][0] == "左側可超車":
      out["alert"][1] = car_behind(tracks, cs.vEgo, turn, scale)
    around = fresh("allAround")
    if around is not None and around.corner and radar is not None and 0.0 <= age("allAround") < 0.5:
      self.all_around(out, around, leads, cs, turn, now, scale, path)
      returns = []
    else:
      returns = self.from_radar_tracks(out, points, leads, tracks, cs, turn, now, scale, path, age)
    out["returns"] = [rounded(r, 1) for r in returns] if SHOW_STATIONARY else []
    still = out.get("still", [0] * len(out["vehicles"]))
    beside = [(lat, bool(oncoming)) for (d, lat, _, oncoming, _), parked in zip(out["vehicles"], still, strict=True)
              if not parked and -25.0 < d < 40.0 and 2.2 < abs(lat) < (7.0 if oncoming else 4.6)]
    self.roads_of(sm, out, fresh, age, now, dt, cs, model, beside)
    placed = self.map_road  # without the map they stay where they were measured
    for i, (d, lat) in enumerate(self.own.place([(d, lat, on, angle) for d, lat, _, on, angle in out["vehicles"]]) if placed else ()):
      vehicle = out["vehicles"][i]
      if still[i] and math.hypot(d - vehicle[0], lat - vehicle[1]) > OFF_ROAD:
        still[i] = 2  # the page leaves it out
      vehicle[:2] = round(d, 1), round(lat, 2)
    self.beside_road(out, model, around if around is not None and 0.0 <= age("allAround") < 0.5 else None, sm, fresh, age, cs, turn, now)
    return dumps(out)

  def beside_road(self, out, model, around, sm, fresh, age, cs, turn, now):
    """Guard rails and what else stands beside the road. Only for the eyes: the page goes on without"""
    if self.standing_failed:
      return
    try:
      if str(getattr(cs, "gearShifter", "")) == "reverse":
        self.standing.reset()
        return
      motion = fresh("deviceMotion") if 0.0 <= age("deviceMotion") < 0.2 else None
      yaw = -float(motion.angularVelocityDevice.z) if motion is not None and motion.angularVelocityDevice.valid else turn
      seen = self.standing.update(around, sm.logMonoTime["allAround"] / 1e9 if around is not None else None, float(cs.vEgo), yaw, now,
                                  self.own.beyond if out["pose"] is not None else None)
      out["ground"] = self.standing.at()
      if seen is not None:
        out["beside"] = seen
      if not self.map_road:
        rails = [[self.standing.ours(*p) for p in line] for line in self.standing.rails]
        edges = [(list(e.x), list(e.y)) for e in model.roadEdges] if model is not None and len(model.roadEdges) == 2 == len(model.roadEdgeStds) else None
        road = self.seen_road.update(edges, edges and list(model.roadEdgeStds), rails, float(cs.vEgo), yaw, now, self.camera_to_bumper)
        if road is not None:
          out["seen"] = road
          out["notes"] = [note for note in out["notes"] if note != "NO GPS" and not note.startswith("MAP ")]
        if self.standing.begun != self.ground:
          self.ground = self.standing.begun
          self.driven.reset()
        ids, still = out.get("ids"), out.get("still")
        moving = [(ids[i] if ids else -100 - i, d, lat, angle + (math.pi if oncoming else 0.0))
                  for i, (d, lat, _, oncoming, angle) in enumerate(out["vehicles"]) if not (still and still[i])]
        out["driven"] = self.driven.update(moving, self.standing, road, rails, now)
        if model is not None:
          out["path"] = seen_way(model.position.x, model.position.y, self.camera_to_bumper)
    except Exception as e:
      self.standing_failed = True
      self.log(f"mapweb standing: {e!r}")

  def next_gap(self, out, around, now):
    """The gap in the lane where we signal to"""
    if now - self.asked > 3.0:
      self.asked, self.gap_on = now, self.params.get_bool("Ev6MergeGap") if self.params is not None else True
      self.map_road = self.params is None or not self.params.get_bool("Ev6SeenRoad")
    if around is not None and self.gap_on and around.merge.on and (out["alert"] is None or out["alert"][0] in ("左後有車接近", "右後有車接近")):
      merge = around.merge
      out["alert"] = gap_words(merge.state, merge.away, merge.faster, merge.arrives, merge.gap, merge.grows, self.metric, merge.right)

  def all_around(self, out, around, leads, cs, turn, now, scale, path):
    """The vehicles out of the one list of all radars and the camera"""
    found = self.traffic.update(around.vehicles, leads, cs.vEgo, turn, now)
    vehicles = [scene.Vehicle(q[1], q[2], "lead" if q[9] else "around", q[4]) for q in found]
    angles = self.headings.update(vehicles, cs.vEgo, turn, now, path)
    out["vehicles"] = [[round(v.d, 1), round(v.lat, 2), v.kind, int(v.oncoming), round(a if q[7] is None else q[7], 3)]
                       for v, a, q in zip(vehicles, angles, found, strict=True)]
    out["ids"], out["still"] = [q[0] for q in found], [int(q[5]) for q in found]
    out["speeds"] = [None if q[6] is None or q[4] or q[5] else round(max(q[6], 0.0) * scale) for q in found]
    out["braking"] = [i for i, q in enumerate(found) if q[8]]
    out["next"] = flow(found, around.vehicles, cs.vEgo)
    kinds = [q[3] for q in found]
    if self.camera is not None:
      try:
        self.recognise(self.camera.kinds, now)
        self.camera.echoes.own = cs.vEgo, turn
        scooters, large = self.camera.scooters(vehicles, now), self.camera.large
        kinds = [kind or ("scooter" if i in scooters else "large" if i in large else None) for i, kind in enumerate(kinds)]
        out["camera"] = {"scooters": [], "large": [], "people": self.camera.people(vehicles, now)}
      except Exception as e:
        if not self.camera_failed:
          self.log(f"mapweb camera: {e!r}")
        self.camera_failed = True
    out["kinds"] = [kind or "sedan" for kind in kinds]

  def from_radar_tracks(self, out, points, leads, tracks, cs, turn, now, scale, path, age):
    """The same without that list. Returns the radar returns that are no vehicle"""
    vehicles, returns = self.filter.update(points, leads, cs.vEgo, age("radarTracks"), now, turn, self.camera.drives(now) if self.camera is not None else ())
    angles = self.headings.update(vehicles, cs.vEgo, turn, now, path)
    out["vehicles"] = [[round(v.d, 1), round(v.lat, 2), v.kind, int(v.oncoming), round(a, 3)] for v, a in zip(vehicles, angles, strict=True)]
    out["speeds"] = vehicle_speeds(vehicles, tracks, cs.vEgo, turn, scale)
    out["braking"] = self.brakes.update(vehicles, tracks, cs.vEgo, turn, now)
    if self.camera is not None:
      try:
        self.recognise(self.camera.kinds, now)
        self.camera.echoes.own = cs.vEgo, turn
        out["camera"] = {"scooters": self.camera.scooters(vehicles, now), "large": self.camera.large,
                         "people": self.camera.people(vehicles, now)}
        for i, shift in self.camera.shifts.items():
          out["vehicles"][i][0] = round(vehicles[i].d + shift, 1)
      except Exception as e:
        if not self.camera_failed:
          self.log(f"mapweb camera: {e!r}")
        self.camera_failed = True
    return returns

  def roads_of(self, sm, out, fresh, age, now, dt, cs, model, beside):
    """The roads of the map around us and our place on them"""

    gps = fresh("gpsLocationSP")
    if str(getattr(cs, "gearShifter", "")) == "reverse":
      self.phone_pose = PhonePose()
      pose = scene.road_pose(gps, age("gpsLocationSP")) if gps is not None else None
    else:
      motion = fresh("deviceMotion") if 0 <= age("deviceMotion") < .2 else None
      pose = self.phone_pose.update(gps, sm.logMonoTime["gpsLocationSP"] / 1e9, now, float(cs.vEgo), motion)
    if pose is None:
      out["notes"].append("NO GPS")
      self.own.lost()
      return
    speed = round(float(cs.vEgo), 2) if cs.vEgo > 0.25 else 0.0

    def geo(shift):
      return dumps([round(pose[0], 7), round(pose[1], 7), round(pose[2], 4), speed, round(shift, 2)])
    self.geo_json = geo(0.0)
    if not self.map_road:
      self.own.lost()
      return
    self.loader.update(pose[0], pose[1])
    roads = self.loader.roads
    if roads is None:
      out["notes"].append("MAP LOADING" if self.loader.status in ("WAIT", "OK") else f"MAP {self.loader.status}")
      self.own.lost()
      return
    if self.phone_pose.x is not None:
      pose = self.phone_pose.matched(roads, pose, speed, now)
    paint = self.camera.paint.lines(now) if self.camera is not None else [None, None]
    lane, edge = self.lane(model, now, cs.vEgo), self.edge(model)
    roads = self.lanes.update(roads, self.own.own, self.sides(model, paint) if cs.vEgo > 3.0 else None, dt)
    way = self.own.update(roads, pose, dt, lane, beside, edge, paint)
    if self.lane_log is not None:
      self.lane_log.add(pose, speed, lane, paint, edge, self.own, out["road"])
    if roads is not self.roads:
      before, self.roads = self.roads, roads
      self.roads_id += 1
      edges, marks = self.own.edges(roads), markings(roads, tiles.LANE)
      if before is not None:
        degree = math.radians(1) * scene.EARTH
        marks = keep_dashes(marks, ((before.lon - roads.lon) * degree * math.cos(math.radians(roads.lat)), (before.lat - roads.lat) * degree), self.marks)
      self.marks = marks
      self.roads_json = dumps({"id": self.roads_id, "roads": [[rounded(edge.ravel(), 1) for edge in both] for both in surfaces(roads, edges)],
                                "lamps": street_lamps(roads, edges),
                                "marks": self.marks})
    # The two lines beside us as the car sees them: [place in marks, look] of the left and the right one
    out["paint"] = [n for i, seen in zip(self.own.beside(self.marks), paint, strict=True)
                    for n in ((-1, 0) if i is None or seen is None else (i, repaint(self.marks[i][0], seen)))]
    if self.route and out["nav"] is not None:
      way = self.own.along(self.route, pose) or way
    out["path"] = way
    degree = math.radians(1) * scene.EARTH
    out["pose"] = [round((pose[1] - roads.lon) * degree * math.cos(math.radians(roads.lat)), 2), round((pose[0] - roads.lat) * degree, 2),
                   round(pose[2], 4), speed, round(self.own.shift, 2), self.roads_id]
    self.geo_json = geo(self.own.shift)


class Feed:
  """One reader of the message queues however many phones watch, and none before the first one does.

  Queue slots are few and only freed by a reset, so the subscriber is made once and kept.
  """
  def __init__(self, make_source, log=lambda message: None):
    self.make_source = make_source
    self.log = log
    self.condition = threading.Condition()
    self.clients = 0
    self.watching = 0  # of them, those that show what the car's own camera sees
    self.sequence = 0
    self.state = b""
    self.roads = (0, b"")
    self.geo = b""
    self.route = (0, b"")
    self.around, self.looking = b"", 0  # the page with all radars, and how many phones show it
    threading.Thread(target=self._run, daemon=True).start()

  def join(self, camera=False) -> bool:
    with self.condition:
      if self.clients >= MAX_CLIENTS:
        return False
      self.clients += 1
      self.watching += camera
      self.condition.notify_all()
      return True

  def leave(self, camera=False):
    with self.condition:
      self.clients -= 1
      self.watching -= camera

  def wait(self, sequence, timeout):
    with self.condition:
      self.condition.wait_for(lambda: self.sequence != sequence, timeout)
      return self.sequence, self.state, self.roads, self.geo, self.route

  def _run(self):
    source = None
    while True:
      with self.condition:
        self.condition.wait_for(lambda: self.clients > 0)
      start = time.monotonic()
      try:
        if source is None:
          source = self.make_source()
        state, roads, geo, route, *around = source()
        with self.condition:
          self.sequence += 1
          self.state, self.roads, self.geo, self.route = state, roads, geo, route
          self.around = around[0] if around else b""
          self.condition.notify_all()
      except Exception as e:  # keep serving, the page shows stale data as disconnected
        self.log(f"mapweb: {e!r}")
        time.sleep(1)
      time.sleep(max(0.005, 1 / RATE - (time.monotonic() - start)))


def local_host(header) -> bool:
  """Only addresses typed as an IP or a local name, so other web sites cannot reach the page through DNS."""
  host = (header or "").rsplit(":", 1)[0].strip("[]").lower()
  if host == "localhost" or host.endswith(".local"):
    return True
  try:
    ipaddress.ip_address(host)
    return True
  except ValueError:
    return False


def vehicle_speeds(vehicles, tracks, v_ego, turn, scale) -> list:
  """How fast each vehicle drives over the ground, in m/s without a scale. None when it comes towards us or no radar is near it.
  tracks: (d, lat, relative speed)"""
  out = []
  for v in vehicles:
    near = [(abs(d - v.d) + 2 * abs(lat - v.lat), v_rel, lat) for d, lat, v_rel in tracks
            if abs(d - v.d) < 3.0 and abs(lat - v.lat) < 1.2 and math.isfinite(v_rel)]
    speed = ground_speed(*min(near)[1:], v_ego, turn) if near and not v.oncoming else None
    out.append(None if speed is None or speed < -1.0 else max(speed, 0.0) if scale is None else round(max(speed, 0.0) * scale))
  return out


class Brakes:
  """Which of the vehicles that go our way slow down, or stand after that: their brake lamps are lit on the page. Worked out from the speed that the
  radar measures, nobody sees the lamps. So a light touch of the brake stays unseen"""
  SPAN, LEAST = 0.7, 0.4   # s of its speed that count, and at least
  ON, OFF = -1.0, -0.4     # m/s^2
  STAND, GO = 0.6, 1.2     # m/s
  JUMP = 1.5               # m/s from one time to the next: another radar or another car

  def __init__(self):
    self.known = []  # [d, lat, [(t, speed)], lit]

  def update(self, vehicles, tracks, v_ego, turn, now) -> list[int]:
    """Their places in the list. tracks as in vehicle_speeds"""
    speeds = vehicle_speeds(vehicles, tracks, v_ego, turn, None)
    before = [k for k in self.known if -0.1 < now - k[2][-1][0] < 0.5]
    self.known, out = [], []
    for i, (v, speed) in enumerate(zip(vehicles, speeds, strict=True)):
      if speed is None:
        continue
      near = [(abs(k[0] - v.d) + 2 * abs(k[1] - v.lat), j) for j, k in enumerate(before) if abs(k[0] - v.d) < 3.0 and abs(k[1] - v.lat) < 1.2]
      way, lit = before.pop(min(near)[1])[2:] if near else ([], False)
      if way and abs(speed - way[-1][1]) > self.JUMP:
        way, lit = [], False
      if not way or now > way[-1][0]:
        way = [p for p in way if now - p[0] < self.SPAN] + [(now, speed)]
      if way[-1][0] - way[0][0] >= self.LEAST:
        t, s = np.array(way).T
        slope = float(np.polyfit(t - now, s, 1)[0])
        if speed < self.STAND:
          lit = True
        elif slope < self.ON:
          lit = True
        elif slope > self.OFF and (speed > self.GO or slope > 0.3):
          lit = False
      self.known.append([v.d, v.lat, way, lit])
      if lit:
        out.append(i)
    return out


def car_behind(tracks, v_ego, turn, scale) -> str:
  """For the hint to overtake: the car behind in the left lane that is here first. tracks as in vehicle_speeds"""
  cars = [(-d - CARS, v_rel, ground_speed(v_rel, lat, v_ego, turn)) for d, lat, v_rel in tracks
          if d < -CARS and 1.6 < lat < 5.4 and math.isfinite(v_rel)]
  cars = [car for car in cars if car[2] > 5.0]  # slower things are the roadside
  if not cars:
    return "左後方沒看到車，請自己再確認"
  gap, v_rel, speed = min(cars, key=lambda car: (car[0] / car[1] if car[1] > 0.3 else math.inf, car[0]))
  after = "沒有比我們快" if v_rel <= 0.3 else f"約 {round(gap / v_rel)} 秒後追上" if gap / v_rel < 60 else "一分鐘以上才會追上"
  return f"後車 {round(speed * scale)} {'km/h' if scale > 3 else 'mph'}，{after}，請自己再確認"


def clean_place(data) -> dict:
  name = text(data["name"], 20).strip()
  if not name:
    raise ValueError("place without a name")
  return {"name": name, "lon": number(data["lon"], -180, 180), "lat": number(data["lat"], -90, 90)}


class Places:
  """The driver's own places. A name is there once: keeping it again moves it."""
  def __init__(self):
    self.lock = threading.Lock()

  def show(self) -> list[dict]:
    try:
      return [clean_place(place) for place in json.loads(PLACES_FILE.read_text())][:MAX_PLACES]
    except (OSError, ValueError, KeyError, TypeError):
      return []

  def _write(self, places):
    new = PLACES_FILE.with_suffix(".new")
    with open(new, "w") as f:
      json.dump(places, f, ensure_ascii=False)
      f.flush()
      os.fsync(f.fileno())
    os.replace(new, PLACES_FILE)

  def keep(self, data) -> list[dict]:
    """`was`: the name of the place that this one replaces"""
    place = clean_place(data)
    with self.lock:
      places = self.show()
      names = [p["name"] for p in places]
      was = data.get("was")
      at = names.index(was) if was in names else names.index(place["name"]) if place["name"] in names else len(names)
      places[at:at + 1] = [place]
      places = [p for i, p in enumerate(places) if i == at or p["name"] != place["name"]]
      if len(places) > MAX_PLACES:
        raise ValueError("too many places")
      self._write(places)
      return places

  def forget(self, data) -> list[dict]:
    with self.lock:
      places = [p for p in self.show() if p["name"] != data["name"]]
      self._write(places)
      return places


class PhoneSignal:
  """The turn signal buttons. The page repeats a press as long as it lasts, card switches off without that."""
  def __init__(self, params):
    self.params, self.lock = params, threading.Lock()
    self.id, self.side = 0, ""

  def press(self, data) -> dict:
    """{"side": "left", "right" or "" for off}: a new press, answers with its id. {"repeat": id}: it is still wanted"""
    with self.lock:
      if "repeat" in data:
        if not self.side or data["repeat"] != self.id:  # another phone or a later press goes before
          return {"id": 0}
      else:
        if data["side"] not in ("left", "right", ""):
          raise ValueError("side")
        self.id, self.side = max(time.time_ns() // 1_000_000, self.id + 1), data["side"]
      self.params.put("Ev6PhoneSignal", {"side": self.side, "id": self.id, "time": time.monotonic()}, block=True)
      return {"id": self.id}


# Settings that the page may change, with the values it may set. Only those that take effect at once: the others stay in sunnylink
QUICK = {"LongitudinalPersonality": (0, 1, 2), "AutoLaneChangeTimer": (0, 1, 3), "SpeedLimitMode": (0, 1, 2, 3),
         "Ev6RearGuard": (False, True), "Ev6CutIn": (False, True), "Ev6MergeGap": (False, True), "Ev6MergeSpeed": (False, True), "Ev6ScooterGuard": (False, True), "Ev6SeenRoad": (False, True),
         "Ev6CrossTraffic": (0, 1, 2), "Ev6TJunction": (0, 1, 2, 3), "Ev6TrafficLight": (False, True), "Ev6LaneGuard": (0, 1, 2),
         "Ev6OvertakeHint": (False, True), "Ev6AutoOvertake": (False, True)}


class Quick:
  def __init__(self, params):
    self.params = params

  def show(self) -> dict:
    out = {}
    for key, values in QUICK.items():
      try:
        out[key] = self.params.get_bool(key) if values[0] is False else int(self.params.get(key, return_default=True))
      except Exception:  # params library from before the setting existed
        continue
    return out

  def change(self, data) -> dict:
    key, value = data["key"], data["value"]
    if key not in QUICK or not any(value is v if isinstance(v, bool) else type(value) is int and value == v for v in QUICK[key]):
      raise ValueError("setting")
    if key == "Ev6AutoOvertake" and value and not self.params.get_bool("Ev6OvertakeHint"):
      raise ValueError("needs the hint")
    if isinstance(value, bool):
      self.params.put_bool(key, value, block=True)
    else:
      self.params.put(key, value, block=True)
    return self.show()


class Trip:
  """The route that the phone chose, in NavDestination. Gone when the car is switched off."""
  def __init__(self, params):
    self.params = params
    self.places = Places()
    self.signal = PhoneSignal(params)
    self.park_button = self.guide = None
    self.quick = Quick(params)
    self.router = offline_route.OfflineRouter()

  def show(self) -> dict | None:
    trip = self.params.get("NavDestination")
    return None if not trip else {"name": trip.get("name", ""), "assist": trip.get("assist", 0), "offline": trip.get("offline", False)}

  def google_mode(self) -> int:
    try:
      return int(self.params.get(google_guide.PARAM) or 0)
    except Exception:  # params library from before the setting existed
      return google_guide.OFF

  def offline(self) -> bool:
    return offline_route.enabled(self.params)

  def plan(self, data) -> dict:
    """Ways that the device finds itself, like the answer of Mapbox. None found: an empty list, then the page asks Mapbox"""
    ends = [[number(p[0], -180, 180), number(p[1], -90, 90)] for p in (data["from"], data["to"])]
    heading = None if data.get("heading") is None else number(data["heading"], 0, 360)
    if not self.offline():
      return {"routes": []}
    try:
      return {"routes": self.router.routes(*ends, heading, others=2)}
    except Exception:
      return {"routes": []}

  def handle(self, path, data) -> dict | None:
    if path == "/route":
      self.params.put("NavDestination", clean_route(data), block=True)
    elif path == "/assist":
      trip = self.params.get("NavDestination")
      if trip:
        self.params.put("NavDestination", trip | {"assist": clean_assist(data)}, block=True)
    elif path == "/stop":
      self.params.remove("NavDestination")
    elif path == "/signal":
      return self.signal.press(data)
    elif path == "/seek" and self.park_button is not None:
      return self.park_button.press(data)
    elif path == "/guide" and self.park_button is not None:
      return self.guide.press(data)
    elif path == "/autosignal":
      if not isinstance(data["on"], bool):
        raise ValueError("on")
      self.params.put_bool("Ev6NavSignal", data["on"], block=True)
      return {"on": data["on"]}
    elif path == "/set":
      return {"quick": self.quick.change(data)}
    elif path == "/keep":
      return {"places": self.places.keep(data)}
    elif path == "/forget":
      return {"places": self.places.forget(data)}
    elif path == "/plan":
      return self.plan(data)
    elif path == "/link":
      return {"url": follow_link(data["url"])}
    else:
      return None
    return {"trip": self.show()}


# The next maneuver for the EV6's own cluster, as the text that addioCable's bridge in the head unit takes from Android Auto (aa_nav.sock):
# S <1 guiding, 2 ended>, T <side: 1 left, 2 right, 3 none> <event> <roundabout angle> <exit> <road>, D <m> <s> <m * 1000> <unit: 1 m>
TBT_SIDES = {"left": 1, "sharp left": 1, "slight left": 1, "uturn": 1, "right": 2, "sharp right": 2, "slight right": 2}  # a U-turn is to the left here
TBT_EVENTS = {"depart": 1, "merge": 10, "on ramp": 7, "off ramp": 8, "fork": 9, "arrive": 19}
TBT_ROUNDABOUTS = ("roundabout", "rotary")
# clockwise degrees of the way out in the bridge's terms: 180 is straight on, 90 to the right
TBT_ANGLES = {"sharp right": 45, "right": 90, "slight right": 135, "straight": 180, "slight left": 225, "left": 270, "sharp left": 315, "uturn": 0}
TBT_AGE = 3.0  # s, navd sends one a second


TURN_WORDS = {"left": "左轉", "right": "右轉", "slight left": "靠左", "slight right": "靠右", "sharp left": "左急轉", "sharp right": "右急轉",
              "uturn": "迴轉", "straight": "直行"}
KIND_WORDS = {"on ramp": "上匝道", "off ramp": "下匝道", "roundabout": "進圓環", "rotary": "進圓環", "exit roundabout": "出圓環", "exit rotary": "出圓環",
              "merge": "匯入"}


def turn_text(kind, modifier, road) -> str:
  """"中山路右轉". road: as in offline_route.name_turns, or only the name, as from Mapbox and Google"""
  road, words = road.strip(), KIND_WORDS.get(kind) or TURN_WORDS.get(modifier, "")
  if not words or kind == "arrive" or not road or any(w in road for w in ("轉", "靠左", "靠右", "直行", "匝道", "圓環")):
    return road or words
  if road.startswith("從"):
    return road + words
  if road.startswith("往"):
    return words + road
  if ":" in road or "," in road or kind in KIND_WORDS:  # a sign with several places
    return f"{words}往{road}"
  return (f"{road} 號公路" if road.isdigit() else road) + words


def tbt_lines(kind, modifier, distance, road) -> list[str]:
  side = TBT_SIDES.get(modifier, 3)
  angle = 0
  if kind in TBT_ROUNDABOUTS:
    event, side, angle = 13, 2, TBT_ANGLES.get(modifier, 180)
  elif modifier == "uturn":
    event = 6
  elif kind in TBT_EVENTS:
    event = TBT_EVENTS[kind]
  elif side == 3 or kind == "new name":
    event, side = 14, 3
  else:
    event = 3 if "slight" in modifier else 5 if "sharp" in modifier else 4
  road = " ".join("".join(c if c.isprintable() else " " for c in road).split())[:60]
  meters = min(max(round(distance), 0), 999_999)
  return ["S\t1", f"T\t{side}\t{event}\t{angle}\t0\t{road}", f"D\t{meters}\t0\t{meters * 1000}\t1"]


class Guide:
  """GET /nav for others in the car: JSON, and with /nav.txt only the lines for the head unit. It listens only once somebody asked"""
  def __init__(self, make_sm=None, clock=time.monotonic):
    self.make_sm, self.clock = make_sm, clock
    self.sm, self.lock = None, threading.Lock()

  def show(self) -> dict:
    with self.lock:
      if self.sm is None:
        if self.make_sm is None:
          from openpilot.cereal import messaging
          self.make_sm = lambda: messaging.SubMaster(["navInstruction"])
        self.sm = self.make_sm()
      self.sm.update(0)
      nav = self.sm["navInstruction"]
      fresh = self.sm.seen["navInstruction"] and self.sm.valid["navInstruction"] and \
              self.clock() - self.sm.logMonoTime["navInstruction"] / 1e9 < TBT_AGE and math.isfinite(nav.maneuverDistance)
      if not fresh:
        return {"active": False, "lines": ["S\t2"]}
      return {"active": True, "type": nav.maneuverType, "modifier": nav.maneuverModifier, "distance": round(nav.maneuverDistance),
              "road": nav.maneuverPrimaryText, "remaining": round(nav.distanceRemaining), "seconds": round(nav.timeRemaining),
              "lines": tbt_lines(nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance,
                                 turn_text(nav.maneuverType, nav.maneuverModifier, nav.maneuverPrimaryText))}


def make_handler(feed, trip, recogniser=None, guide=None, shelf=None):
  shelf = shelf or Shelf()

  class Handler(BaseHTTPRequestHandler):
    timeout = 10

    def log_message(self, *args):
      pass

    def _reply(self, status, kind, body=b"", download=False):
      self.send_response(status)
      self.send_header("Content-Type", kind)
      if download:
        self.send_header("Content-Disposition", 'attachment; filename="EV6-segments.txt"')
      self.send_header("Cache-Control", "no-store")
      self.send_header("X-Content-Type-Options", "nosniff")
      self.send_header("Content-Security-Policy", MAPBOX_POLICY if mapbox_token() else POLICY)
      if kind != "text/event-stream":
        self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)

    def do_GET(self):
      if not local_host(self.headers.get("Host")):
        self._reply(403, "text/plain")
      elif self.path in ("/", "/tesla"):  # the second is where it was before it was the only one
        self._reply(200, "text/html; charset=utf-8", PAGE.read_bytes())
      elif self.path == "/plan":
        self._reply(200, "text/html; charset=utf-8", PLAN_PAGE.read_bytes())
      elif self.path == "/around":
        self._reply(200, "text/html; charset=utf-8", AROUND_PAGE.read_bytes())
      elif self.path == "/shadow":
        template = Path(__file__).with_name("shadow_mail.html").read_text()
        body = template.replace("__DAILY__", escape(shadow_report(shelf.folder).decode()))
        self._reply(200, "text/html; charset=utf-8", body.encode())
      elif self.path in ("/shadow/segments", "/shadow/segments.txt", "/shadow/segments.json"):
        from openpilot.system.mapweb.alert_segments import device_report
        as_json = self.path.endswith(".json")
        status, report = device_report(as_json)
        self._reply(status, "application/json" if as_json and status == 200 else "text/plain; charset=utf-8", report.encode(), download=status == 200 and self.path.endswith(".txt"))
      elif self.path == "/replay":
        self._reply(200, "text/html; charset=utf-8", REPLAY_PAGE.read_bytes())
      elif self.path == "/replay/list":
        self._reply(200, "application/json", dumps(shelf.show()))
      elif self.path.startswith("/replay/"):
        try:
          self._reply(200, "application/json", dumps(load_event(self.path.removeprefix("/replay/"), shelf.folder)))
        except (OSError, ValueError, EOFError):
          self._reply(404, "text/plain")
      elif self.path == "/around/feed":
        self._around()
      elif self.path == "/three.js":
        self._reply(200, "text/javascript; charset=utf-8", THREE_FILE.read_bytes())
      elif self.path == "/config":
        self._reply(200, "application/json", dumps({"mapbox": mapbox_token(), "trip": trip.show(), "offline": trip.offline(),
                                                     "places": trip.places.show(), "quick": trip.quick.show(),
                                                     "recognise": recogniser and recogniser.show()}))
      elif self.path.split("?")[0] == "/look" and recogniser is not None:
        seen = recogniser.look()
        self._reply(404 if seen is None else 200, "image/png", seen or b"")
      elif self.path in ("/car", "/othercar"):
        try:
          self._reply(200, "application/octet-stream", (CAR_FILE if self.path == "/car" else OTHER_CAR_FILE).read_bytes())
        except OSError:
          self._reply(404, "text/plain")
      elif self.path in ("/nav", "/nav.txt") and guide is not None:
        nav = guide.show()
        if self.path == "/nav":
          self._reply(200, "application/json", dumps(nav))
        else:
          self._reply(200, "text/plain; charset=utf-8", "".join(line + "\n" for line in nav["lines"]).encode())
      elif self.path == "/feed":
        self._feed(False)
      elif self.path == "/feed?geo=1":
        self._feed(mapbox_token() is not None)
      elif self.path == "/feed?geo=1&camera=1":
        self._feed(mapbox_token() is not None, True)
      else:
        self._reply(404, "text/plain")

    def _keep_car(self):
      """Bytes from our own page only: another web site cannot send this type without asking first, which is never answered"""
      host = self.headers.get("Host")
      if not local_host(host) or self.headers.get("Origin") != f"http://{host}" or self.headers.get("Content-Type") != "application/octet-stream":
        self._reply(403, "text/plain")
        return
      try:
        size = int(self.headers.get("Content-Length") or 0)
        if not 0 <= size <= MAX_CAR:
          raise ValueError("size")
        keep_car(self.rfile.read(size))
      except (ValueError, KeyError, TypeError, AttributeError, OSError):
        self._reply(400, "text/plain")
        return
      self._reply(200, "application/json", b"{}")

    def _google(self):
      """The next turn of Google Maps, from our phone app. A web site cannot send this type without asking first, which is never answered"""
      host = self.headers.get("Host")
      if not local_host(host) or self.headers.get("Origin") not in (None, f"http://{host}") or self.headers.get("Content-Type") != "application/json":
        self._reply(403, "text/plain")
        return
      try:
        size = int(self.headers.get("Content-Length") or 0)
        if not 0 < size <= 4000:
          raise ValueError("size")
        google_guide.keep(json.loads(self.rfile.read(size)), time.monotonic())
        mode = trip.google_mode()
      except (ValueError, KeyError, TypeError, AttributeError, OSError):
        self._reply(400, "text/plain")
        return
      self._reply(200, "application/json", dumps({"mode": mode}))

    def do_POST(self):
      if self.path == "/othercar":
        self._keep_car()
        return
      if self.path == "/google":
        self._google()
        return
      # JSON from our own page only: another web site can neither set this type nor hide where it comes from
      host, origin = self.headers.get("Host"), self.headers.get("Origin")
      if not local_host(host) or origin != f"http://{host}" or self.headers.get("Content-Type") != "application/json" or not mapbox_token():
        self._reply(403, "text/plain")
        return
      try:
        size = int(self.headers.get("Content-Length") or 0)
        if not 0 < size <= MAX_BODY:
          raise ValueError("size")
        data = json.loads(self.rfile.read(size))
        if self.path == "/recognise" and recogniser is not None:
          if not isinstance(data["on"], bool):
            raise ValueError("on")
          recogniser.switch(data["on"])
          answer = {"recognise": recogniser.show()}
        else:
          answer = trip.handle(self.path, data)
      except (ValueError, KeyError, TypeError, AttributeError, OSError):
        self._reply(400, "text/plain")
        return
      if answer is None:
        self._reply(404, "text/plain")
      else:
        self._reply(200, "application/json", dumps(answer))

    def _around(self):
      if not feed.join():
        self._reply(503, "text/plain", b"too many viewers")
        return
      with feed.condition:
        feed.looking += 1
      try:
        self._reply(200, "text/event-stream")
        sequence = -1
        while True:
          sequence, *_ = feed.wait(sequence, 2.0)
          self.wfile.write(b"data: " + feed.around + b"\n\n" if feed.around else b": waiting\n\n")
          self.wfile.flush()
      except OSError:  # the phone left
        pass
      finally:
        with feed.condition:
          feed.looking -= 1
        feed.leave()

    def _feed(self, with_geo, camera=False):
      if not feed.join(camera):
        self._reply(503, "text/plain", b"too many viewers")
        return
      try:
        self._reply(200, "text/event-stream")
        sequence, sent, sent_route = -1, 0, 0
        while True:
          last, (sequence, state, roads, geo, route) = sequence, feed.wait(sequence, 2.0)
          if sequence == last:
            self.wfile.write(b": waiting\n\n")
            continue
          if roads[0] != sent and roads[1]:
            self.wfile.write(b"event: roads\ndata: " + roads[1] + b"\n\n")
            sent = roads[0]
          if with_geo and route[0] != sent_route:
            self.wfile.write(b"event: route\ndata: " + route[1] + b"\n\n")
            sent_route = route[0]
          if with_geo:
            self.wfile.write(b"event: geo\ndata: " + (geo or b"null") + b"\n\n")
          if state:
            self.wfile.write(b"data: " + state + b"\n\n")
          self.wfile.flush()
      except OSError:  # the phone left
        pass
      finally:
        feed.leave(camera)
  return Handler


class Server(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True

  def handle_error(self, request, client_address):
    pass


def main():
  from openpilot.cereal import messaging
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  try:
    os.nice(10)
  except OSError:
    pass

  def make_source():
    sm = messaging.SubMaster(SERVICES)
    params = Params()
    snapshot = Snapshot(Paths.mapd_root(), 1.52, params.get_bool("IsMetric"), cloudlog.warning)
    snapshot.lane_log = LaneLog(log=cloudlog.warning)

    snapshot.recogniser, snapshot.params = recogniser, params
    snapshot.park_button, snapshot.guide = park_button, guide
    pm = messaging.PubMaster(["parkSearch"])
    camera, can = StockCamera(1.52), []

    def look():
      """All of `can`: one message in five has the lines, one in three the objects, one in fifty the DRV. A socket is made once and kept, like the
      others"""
      if not can:
        can.append(messaging.sub_sock("can"))
      if not feed.watching:
        snapshot.camera = None
      elif snapshot.camera is None:  # what waited in the queue is old
        messaging.drain_sock_raw(can[0])
        snapshot.camera = camera
      for raw in messaging.drain_sock_raw(can[0]):
        snapshot.spaces.message(raw)  # first: a parking hangs on it, whatever goes wrong in the others
        snapshot.drv.message(raw)
        snapshot.ultrasonic.message(raw)
        snapshot.auto_park.message(raw)
        if snapshot.camera is not None:
          camera.message(raw)

    def source():
      sm.update(0)
      try:
        look()
      except Exception as e:  # the map goes on without it
        cloudlog.warning(f"mapweb camera: {e!r}")
        snapshot.camera = None
      state = snapshot.update(sm, time.monotonic())
      around = b""
      if feed.looking:
        try:
          around = snapshot.radars.show(sm, snapshot.spaces.spaces, time.monotonic())
        except Exception as e:
          cloudlog.warning(f"mapweb around: {e!r}")
      if snapshot.park_order:
        order = messaging.new_message("parkSearch", valid=True)
        order.parkSearch = snapshot.park_order
        pm.send("parkSearch", order)
      return state, (snapshot.roads_id, snapshot.roads_json), snapshot.geo_json, (snapshot.route_id, snapshot.route_json), around
    return source

  feed = Feed(make_source, cloudlog.warning)
  params = Params()
  trip = Trip(params)
  trip.park_button = park_button = ParkButton()
  trip.guide = guide = ParkGuide(cloudlog.warning)
  recogniser = Recogniser(lambda: feed.watching > 0, lambda: not params.get_bool("IsOffroad"), lambda: not params.get_bool("NetworkMetered"),
                          cloudlog.warning)
  while True:
    try:
      with Server(("0.0.0.0", PORT), make_handler(feed, trip, recogniser, Guide())) as server:
        server.serve_forever()
    except OSError:
      cloudlog.exception("mapweb: cannot listen")
      time.sleep(10)


if __name__ == "__main__":
  main()
