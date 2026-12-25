#!/usr/bin/env python3
"""The tilted map as a web page for phones on the same network: http://<device ip>:8099

The phone does the drawing, the device sends geometry relative to the car.

With a Mapbox public token in TOKEN_FILE the page draws the car on a Mapbox map instead of the offline one, which the phone loads over its own
internet connection. Only then, and only for a page showing that map, the position is sent to the phone.

The page can also choose a route. It asks Mapbox for one itself, and this server writes it to NavDestination: the route
and how much openpilot does with it. selfdrive/navigation/navd.py follows it. In the mode that also turns, the Parallax model sees the route and
follows it by itself. Other models turn only where the driver also uses the blinker.

/hda lists the last drives and checks one of them with tools/ev6/nav_check.py, only while the car is off.

The two buttons for the turn signals only make light (selfdrive/car/nav_signal.py): openpilot does not see them as the driver's blinker.
"""
import html
import importlib.util
import ipaddress
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from openpilot.selfdrive.car.moving import STEER_TO_CURVE, turn_rate

PORT = 8099
RATE = 20.0
MAX_CLIENTS = 4
SERVICES = ["carState", "modelV2", "radarTracks", "radarState", "gpsLocationSP", "selfdriveState", "navInstruction", "navRoute",
            "controlsState", "carOutput", "vehicleParameters", "customReservedRawData1", "customReservedRawData2"]
WHEELBASE = 2.9
MAX_NOSE = 0.35  # rad
BRAKING = -0.7  # m/s^2: our brake lamps on the page, also when openpilot slows down
SHOW_STATIONARY = False  # radar returns that never moved: guard rails, signs, parked cars
RADAR_ERRORS = ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
PAGE = Path(__file__).with_name("index.html")
TOKEN_FILE = Path("/data/ev6_mapbox_token")
PLACES_FILE = Path("/data/ev6_places.json")  # where the driver often goes, kept on the C4 for every phone
MAX_PLACES = 12
POLICY = "default-src 'self' 'unsafe-inline'; img-src data:; frame-ancestors 'none'"
MAPBOX_POLICY = "; ".join((
  "default-src 'none'", "script-src 'self' 'unsafe-inline' 'wasm-unsafe-eval' https://api.mapbox.com/mapbox-gl-js/",
  "style-src 'self' 'unsafe-inline' https://api.mapbox.com/mapbox-gl-js/", "worker-src blob:", "img-src data: blob:",
  "connect-src 'self' https://api.mapbox.com https://events.mapbox.com", "frame-ancestors 'none'"))
CAR_FILE = Path(__file__).with_name("ev6_car.bin")  # 3D model of our own car, credits in ev6_car.txt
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
  return {"id": time.monotonic_ns(), "name": text(data.get("name"), 80), "assist": clean_assist(data), "steps": steps,
          "longitude": number(data["longitude"], -180, 180), "latitude": number(data["latitude"], -90, 90)}


def clean_assist(data) -> int:
  assist = data["assist"]
  if assist not in (0, 1, 2) or isinstance(assist, bool):
    raise ValueError("assist")
  return int(assist)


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


class Steering:
  """What the page shows of the steering: the wheel, the angle that is asked for, and the torque that went to the car.

  Only reads messages. The asked angle comes from the same formula that feeds the angle servo (latcontrol_torque.py), with the sensor offset added
  so that it compares to the wheel. The small highway damping above 90 km/h is not in it. Angles in degrees and torque, left positive.
  """
  def __init__(self, params):
    self.params = params
    self.model = None
    self.harness = False
    self.speeds = None  # where the servo hands over to the original controller, None: servo off
    self.checked = -10.0

  def refresh(self):
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    from opendbc.car.structs import car
    from opendbc.car.vehicle_model import VehicleModel
    from openpilot.cereal import messaging
    from openpilot.selfdrive.controls.lib import ev6_angle_servo
    if self.model is None:
      data = self.params.get("CarParams")
      if not data:
        return
      CP = messaging.log_from_bytes(data, car.CarParams)
      flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_LKA_STEER_MSG
      self.harness = CP.carFingerprint == CAR.KIA_EV6 and CP.flags & flags == flags  # is_ev6_harness, without loading the controller
      self.model = VehicleModel(CP)
    mode = ev6_angle_servo.read_mode(self.params) if self.harness else ev6_angle_servo.OFF
    self.speeds = None if mode == ev6_angle_servo.OFF else ev6_angle_servo.blend_speeds(mode)

  def share(self, speed):
    """How much of the torque is the servo's, 0..1"""
    if self.speeds is None:
      return 0.0
    from openpilot.selfdrive.controls.lib import ev6_angle_servo
    return ev6_angle_servo.weight(speed, self.speeds)

  def __call__(self, cs, controls, output, vehicle, now) -> dict | None:
    """wheel, and while openpilot steers: target, torque in percent of the most it may send, the raw number for the car, share of the servo"""
    if not math.isfinite(cs.steeringAngleDeg):
      return None
    if now - self.checked > 2.0:
      self.checked = now
      self.refresh()
    out = {"wheel": round(cs.steeringAngleDeg, 1)}
    if controls is None or output is None or controls.lateralControlState.which() != "torqueState" or not controls.lateralControlState.torqueState.active:
      return out
    torque, raw = output.actuatorsOutput.torque, output.actuatorsOutput.torqueOutputCan
    if math.isfinite(torque) and math.isfinite(raw):
      out |= {"torque": round(torque * 100), "raw": round(raw), "servo": round(self.share(cs.vEgo), 2)}
    if self.model is not None and vehicle is not None:
      self.model.update_params(max(vehicle.stiffnessFactor, 0.1), max(vehicle.steerRatio, 0.1))
      target = math.degrees(self.model.get_steer_from_curvature(-controls.desiredCurvature, cs.vEgo, vehicle.roll)) + vehicle.angleOffsetDeg
      if math.isfinite(target):
        out["target"] = round(target, 1)
    return out


class Snapshot:
  """Turns the latest messages into what the page draws."""
  def __init__(self, map_root, camera_to_bumper, metric, log=lambda message: None, model_status=lambda: "", long_only=lambda: False, steering=None):
    self.steering = steering
    self.log = log
    self.steering_failed = False
    self.model_status = model_status
    self.long_only = long_only
    self.loader = tiles.RoadLoader(Path(map_root) / "offline", log)
    self.placer = scene.RoadPlacer()
    self.filter = scene.VehicleFilter()
    self.headings = scene.Headings()
    self.camera_to_bumper = camera_to_bumper
    self.metric = metric
    self.roads = None
    self.roads_id = 0
    self.roads_json = b""
    self.geo_json = b""
    self.route = []
    self.route_id = 0
    self.route_json = b""
    self.last = 0.0

  def curve(self, line):
    clipped = scene.clip_curve(line.x, line.y, self.camera_to_bumper, 100.0)
    return None if clipped is None else [rounded(clipped[0], 1), rounded(clipped[1])]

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
    return [round(nav.maneuverDistance), nav.maneuverType, nav.maneuverModifier, nav.maneuverPrimaryText, round(nav.distanceRemaining),
            round(nav.timeRemaining)]

  def update(self, sm, now) -> bytes:
    """now: monotonic seconds, the clock of logMonoTime."""
    dt, self.last = min(max(now - self.last, 0.0), 0.2), now
    self.geo_json = b""

    def fresh(name):
      return sm[name] if sm.seen[name] and sm.alive[name] and sm.valid[name] else None

    def age(name):
      return now - sm.logMonoTime[name] / 1e9

    out = {"notes": [], "metric": self.metric, "vehicles": [], "returns": [], "lines": [], "path": None, "pose": None, "blind": [0, 0]}
    cs, model, radar = fresh("carState"), fresh("modelV2"), fresh("radarTracks")
    out["live"] = cs is not None
    if cs is None:
      out["model"] = self.model_status()
      return dumps(out)

    out["nav"] = self.navigation(sm, fresh)
    own = fresh("customReservedRawData1")  # the side that openpilot signals by itself for the route
    out["signal"] = bytes(own).decode() if own and age("customReservedRawData1") < 1.0 else ""
    head = getattr(model, "parallaxHead", "") if model is not None else ""
    if head and self.long_only():
      out["notes"].append(f"PARALLAX {head} 只管加減速")  # the model that steers does not see the route
    elif head:
      # what the driver has to know: whether the model itself sees the route now
      out["sees"] = int(model.parallaxNav)
      out["notes"].append(f"PARALLAX {head}")

    scale = 3.6 if self.metric else 2.2369363
    out["speed"] = round(max(0.0, cs.vEgoCluster or cs.vEgo) * scale)
    out["set"] = round(cs.vCruiseCluster * (1 if self.metric else 0.621371)) if 0 < cs.vCruiseCluster < 255 else None
    state = fresh("selfdriveState")
    out["engaged"] = bool(state is not None and state.enabled)
    out["alert"] = [state.alertText1, state.alertText2] if state is not None and str(state.alertStatus) != "normal" else None
    out["blind"] = [int(cs.leftBlindspot), int(cs.rightBlindspot)]

    # Our own nose points where the front wheels go, not while standing with the wheel turned
    nose = math.atan(WHEELBASE * STEER_TO_CURVE * cs.steeringAngleDeg) * min(max(cs.vEgo, 0.0) / 2.0, 1.0)
    out["nose"] = round(min(max(nose, -MAX_NOSE), MAX_NOSE), 3)

    if self.steering is not None:
      try:
        out["steer"] = self.steering(cs, fresh("controlsState"), fresh("carOutput"), fresh("vehicleParameters"), now)
      except Exception as e:  # only numbers to look at, the map goes on without them
        if not self.steering_failed:
          self.log(f"mapweb steering: {e!r}")
        self.steering_failed = True

    out["lamps"] = [int(cs.brakePressed or cs.aEgo < BRAKING), int(cs.leftBlinker), int(cs.rightBlinker)]
    signals = fresh("customReservedRawData2")
    if signals and age("customReservedRawData2") < 1.0:
      out["signals"] = json.loads(bytes(signals))
      out["lamps"][1:] = [a | b for a, b in zip(out["lamps"][1:], out["signals"]["lamps"], strict=True)]  # carState leaves out ours

    lanes = path = None
    if model is not None:
      seen = [line for line, prob in zip(model.laneLines, model.laneLineProbs, strict=False) if prob >= 0.5 and len(line.x)]
      near = scene.outer_lanes(seen)
      lanes = near
      edges = [edge for edge, std in zip(model.roadEdges, model.roadEdgeStds, strict=False) if std < 1.0]
      out["lines"] = [[kind, curve] for kind, group in ((0, seen), (1, edges)) for curve in map(self.curve, group) if curve]
      out["path"] = self.curve(model.position)
      path = scene.clip_curve(model.position.x, model.position.y, self.camera_to_bumper, 100.0)

    if radar is not None and any(getattr(radar.errors, key) for key in RADAR_ERRORS):
      radar = None
    if radar is None:
      out["notes"].append("RADAR OFF")
    points = []
    if radar is not None:
      both = {(str(p.radarSource), p.trackId): p for group in (radar.points, radar.displayPoints) for p in group}
      points = [p for p in both.values() if math.isfinite(p.dRel) and math.isfinite(p.yRel)]
    leads, rs = [], fresh("radarState")
    if rs is not None:
      leads = [(lead.dRel, lead.yRel) for lead in (rs.leadOne, rs.leadTwo) if lead.present and (lead.radar or lead.modelProb > 0.5)]
      if len(leads) == 2 and abs(leads[0][0] - leads[1][0]) < 3.0:
        leads.pop()
    turn = turn_rate(cs.vEgo, cs.steeringAngleDeg)
    vehicles, returns = self.filter.update(points, leads, cs.vEgo, age("radarTracks"), now, turn)
    angles = self.headings.update(vehicles, cs.vEgo, turn, now, path)
    out["vehicles"] = [[round(v.d, 1), round(v.lat, 2), v.kind, int(v.oncoming), round(a, 3)] for v, a in zip(vehicles, angles, strict=True)]
    out["returns"] = [rounded(r, 1) for r in returns] if SHOW_STATIONARY else []

    gps = fresh("gpsLocationSP")
    pose = scene.road_pose(gps, age("gpsLocationSP")) if gps is not None else None
    if pose is None:
      out["notes"].append("NO GPS")
      return dumps(out)
    speed = round(max(float(cs.vEgo), 0.0), 2)

    def geo(shift):
      return dumps([round(pose[0], 7), round(pose[1], 7), round(pose[2], 4), speed, round(shift, 2)])
    self.geo_json = geo(0.0)
    self.loader.update(pose[0], pose[1])
    roads = self.loader.roads
    if roads is None:
      out["notes"].append("MAP LOADING" if self.loader.status in ("WAIT", "OK") else f"MAP {self.loader.status}")
      return dumps(out)
    if roads is not self.roads:
      self.roads = roads
      self.roads_id += 1
      self.roads_json = dumps({"id": self.roads_id, "roads": [[rounded(edge[a:b].ravel(), 1) for edge in (roads.left, roads.right)] for a, b in roads.spans]})
    self.placer.place(roads, pose, dt, lanes)
    degree = math.radians(1) * scene.EARTH
    out["pose"] = [round((pose[1] - roads.lon) * degree * math.cos(math.radians(roads.lat)), 2), round((pose[0] - roads.lat) * degree, 2),
                   round(pose[2], 4), speed, round(self.placer.shift, 2), self.roads_id]
    self.geo_json = geo(self.placer.shift)
    return dumps(out)


class Feed:
  """One reader of the message queues however many phones watch, and none before the first one does.

  Queue slots are few and only freed by a reset, so the subscriber is made once and kept.
  """
  def __init__(self, make_source, log=lambda message: None):
    self.make_source = make_source
    self.log = log
    self.condition = threading.Condition()
    self.clients = 0
    self.sequence = 0
    self.state = b""
    self.roads = (0, b"")
    self.geo = b""
    self.route = (0, b"")
    threading.Thread(target=self._run, daemon=True).start()

  def join(self) -> bool:
    with self.condition:
      if self.clients >= MAX_CLIENTS:
        return False
      self.clients += 1
      self.condition.notify_all()
      return True

  def leave(self):
    with self.condition:
      self.clients -= 1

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
        state, roads, geo, route = source()
        with self.condition:
          self.sequence += 1
          self.state, self.roads, self.geo, self.route = state, roads, geo, route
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


class Trip:
  """The route that the phone chose, in NavDestination. Gone when the car is switched off."""
  def __init__(self, params):
    self.params = params
    self.places = Places()
    self.signal = PhoneSignal(params)

  def show(self) -> dict | None:
    trip = self.params.get("NavDestination")
    return None if not trip else {"name": trip.get("name", ""), "assist": trip.get("assist", 0)}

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
    elif path == "/autosignal":
      if not isinstance(data["on"], bool):
        raise ValueError("on")
      self.params.put_bool("Ev6NavSignal", data["on"], block=True)
      return {"on": data["on"]}
    elif path == "/keep":
      return {"places": self.places.keep(data)}
    elif path == "/forget":
      return {"places": self.places.forget(data)}
    elif path == "/link":
      return {"url": follow_link(data["url"])}
    else:
      return None
    return {"trip": self.show()}


class DriveCheck:
  """Runs tools/ev6/nav_check.py on one drive at a time, in a process of its own."""
  COMMAND = [sys.executable, "-m", "tools.ev6.nav_check", "--drive"]
  SHOWN = 12
  STOCK = "AdasNaviIntercept"

  def __init__(self, params):
    self.params = params
    self.lock = threading.Lock()
    self.report = None
    self.drive, self.lines, self.running, self.since = "", [], False, 0.0

  def _run(self, name):
    try:
      root = Path(__file__).resolve().parents[3]
      with subprocess.Popen([*self.COMMAND, name], cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as process:
        for line in process.stdout:
          if not self.params.get_bool("IsOffroad"):
            process.kill()
            self.lines.append("車子啟動了，已停止檢查。")
            break
          if line.startswith("EV6_REPORT "):
            self.report = json.loads(line[11:])
          else:
            self.lines.append(line.rstrip())
      if process.returncode:
        self.lines.append(f"檢查程式中斷了（代碼 {process.returncode}）")
    except Exception as e:
      self.lines.append(repr(e))
    finally:
      self.running = False

  def choose(self, body):
    """Who drives, from the next start of the car on. Raises when the choice is none."""
    stock = {"stock=1": True, "stock=0": False}[body]
    if self.params.get_bool("IsOffroad"):
      self.params.put_bool(self.STOCK, stock, block=True)  # the page that follows shows it

  def mode(self, onroad) -> str:
    try:
      self.params.check_key(self.STOCK)
    except Exception:  # params library from before the setting existed
      return ""
    stock = self.params.get_bool(self.STOCK)
    now = ("現在：原車自己開，C4 只截斷導航", "C4 不轉向也不加減速。改回來後 C4 才會控車。") if stock else ("現在：C4 控車", "跟平常一樣。")
    button = "改回 C4 控車" if stock else "改成原車自己開，C4 只截斷導航"
    form = "" if onroad else f"<form method=post action=/hda><button name=stock value={int(not stock)}>{button}</button></form>"
    return f"<h2>{now[0]}</h2><p>{now[1]}</p>{form}"

  def page(self, query) -> bytes:
    from tools.ev6.nav_check import drives
    found = drives()
    name = urllib.parse.parse_qs(query).get("drive", [""])[0]
    body, onroad = [], not self.params.get_bool("IsOffroad")
    if not self.running:
      body.append(self.mode(onroad))
    if onroad:
      body.append("<h2 class=stop>現在不能檢查</h2><p>C4 還在行車狀態。請停好車，把 C4 切到 off-road（或熄火），再按下面的按鈕。</p>"
                  '<a href="/hda">重新整理</a>')
    elif name in found:
      with self.lock:
        if not self.running:
          self.report = None
          self.drive, self.lines, self.running, self.since = name, [], True, time.monotonic()
          threading.Thread(target=self._run, args=(name,), daemon=True).start()
    if self.drive and not onroad:
      state = f"檢查中，已經 {time.monotonic() - self.since:.0f} 秒，會自動更新…" if self.running else "完成。長按下面的文字全選複製。"
      if self.report is not None and not self.running:
        template = Path(__file__).with_name("ev6_report.html").read_text()
        data = json.dumps(self.report, ensure_ascii=False).replace("<", r"\u003c")
        body.append(template.replace("__REPORT__", data))
      body.append(f"<h2>{html.escape(self.drive)}</h2><p>{state}</p><pre>{html.escape(chr(10).join(self.lines))}</pre>")
    if not onroad and not self.running:
      body.append("<h2>選一趟</h2>")
    for drive, files in list(found.items())[:0 if onroad or self.running else self.SHOWN]:
      when = time.strftime("%m/%d %H:%M", time.gmtime(os.path.getmtime(files[-1]) + 8 * 3600))  # Taiwan, the C4 is on UTC
      body.append(f'<a href="/hda?drive={urllib.parse.quote(drive)}">{when} 結束，約 {len(files)} 分鐘</a>')
    if not found:
      body.append("<p>還沒有行車紀錄。</p>")
    refresh = '<meta http-equiv="refresh" content="3;url=/hda">' if self.running and not onroad else ""
    return ("<!DOCTYPE html><html lang=zh-Hant><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>" + refresh +
            "<title>HDA 檢查</title><style>body{font:17px sans-serif;margin:16px;background:#111;color:#eee}h2{font-size:19px}.stop{color:#ff8a80}"
            "a{display:block;padding:14px;margin:8px 0;background:#263238;color:#fff;border-radius:10px;text-decoration:none}"
            "button{width:100%;padding:14px;font-size:17px;background:#1565c0;color:#fff;border:0;border-radius:10px}"
            "pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:13px;background:#000;padding:10px;border-radius:10px}</style>"
            "<h1>HDA 檢查</h1>" + "".join(body)).encode()


def make_handler(feed, trip, check=None):
  class Handler(BaseHTTPRequestHandler):
    timeout = 10

    def log_message(self, *args):
      pass

    def _reply(self, status, kind, body=b""):
      self.send_response(status)
      self.send_header("Content-Type", kind)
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
      elif self.path == "/":
        self._reply(200, "text/html; charset=utf-8", PAGE.read_bytes())
      elif self.path == "/config":
        self._reply(200, "application/json", dumps({"mapbox": mapbox_token(), "trip": trip.show(), "places": trip.places.show()}))
      elif self.path == "/car":
        try:
          self._reply(200, "application/octet-stream", CAR_FILE.read_bytes())
        except OSError:
          self._reply(404, "text/plain")
      elif check is not None and self.path.partition("?")[0] == "/hda":
        try:
          body = check.page(self.path.partition("?")[2])
        except Exception as e:  # there is no other place where the driver could see it
          body = f"<!DOCTYPE html><meta charset=utf-8><h1>HDA 檢查出錯</h1><pre>{html.escape(repr(e))}</pre>".encode()
        self._reply(200, "text/html; charset=utf-8", body)
      elif self.path == "/feed":
        self._feed(False)
      elif self.path == "/feed?geo=1":
        self._feed(mapbox_token() is not None)
      else:
        self._reply(404, "text/plain")

    def do_POST(self):
      # JSON from our own page only: another web site can neither set this type nor hide where it comes from
      host, origin = self.headers.get("Host"), self.headers.get("Origin")
      if check is not None and self.path == "/hda" and self.headers.get("Content-Type") == "application/x-www-form-urlencoded":
        if not local_host(host) or origin != f"http://{host}":
          self._reply(403, "text/plain")
          return
        try:
          size = int(self.headers.get("Content-Length") or 0)
          if not 0 < size <= 100:
            raise ValueError("size")
          check.choose(self.rfile.read(size).decode())
        except (ValueError, KeyError):
          self._reply(400, "text/plain")
          return
        self.send_response(303)
        self.send_header("Location", "/hda")
        self.send_header("Content-Length", "0")
        self.end_headers()
        return
      if not local_host(host) or origin != f"http://{host}" or self.headers.get("Content-Type") != "application/json" or not mapbox_token():
        self._reply(403, "text/plain")
        return
      try:
        size = int(self.headers.get("Content-Length") or 0)
        if not 0 < size <= MAX_BODY:
          raise ValueError("size")
        answer = trip.handle(self.path, json.loads(self.rfile.read(size)))
      except (ValueError, KeyError, TypeError, AttributeError, OSError):
        self._reply(400, "text/plain")
        return
      if answer is None:
        self._reply(404, "text/plain")
      else:
        self._reply(200, "application/json", dumps(answer))

    def _feed(self, with_geo):
      if not feed.join():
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
        feed.leave()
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
    params, status = Params(), ["", -10.0]
    try:  # like modeld, which reads it once at the start of the drive: it can be changed only while the car is off
      params.check_key("ParallaxLongOnly")
      has_long_only = True
    except Exception:  # params library from before the setting existed
      has_long_only = False

    def model_status():
      if time.monotonic() - status[1] > 2.0:
        status[:] = [(params.get("ParallaxDownload") or "") if params.get_bool("ParallaxModel") else "", time.monotonic()]
      return status[0]

    def long_only():
      return has_long_only and params.get_bool("ParallaxLongOnly")
    snapshot = Snapshot(Paths.mapd_root(), 1.52, params.get_bool("IsMetric"), cloudlog.warning, model_status, long_only, Steering(params))

    def source():
      sm.update(0)
      return snapshot.update(sm, time.monotonic()), (snapshot.roads_id, snapshot.roads_json), snapshot.geo_json, (snapshot.route_id, snapshot.route_json)
    return source

  feed = Feed(make_source, cloudlog.warning)
  trip, check = Trip(Params()), DriveCheck(Params())
  while True:
    try:
      with Server(("0.0.0.0", PORT), make_handler(feed, trip, check)) as server:
        server.serve_forever()
    except OSError:
      cloudlog.exception("mapweb: cannot listen")
      time.sleep(10)


if __name__ == "__main__":
  main()
