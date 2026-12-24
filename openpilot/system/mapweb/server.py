#!/usr/bin/env python3
"""The tilted map as a web page for phones on the same network: http://<device ip>:8099

Read only. The phone does the drawing, the device sends geometry relative to the car.

With a Mapbox public token in TOKEN_FILE the page draws the car on a Mapbox map instead of the offline one, which the phone loads over its own
internet connection. Only then, and only for a page showing that map, the position is sent to the phone.
"""
import importlib.util
import ipaddress
import json
import math
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from openpilot.selfdrive.car.moving import STEER_TO_CURVE, turn_rate

PORT = 8099
RATE = 20.0
MAX_CLIENTS = 4
SERVICES = ["carState", "modelV2", "radarTracks", "radarState", "gpsLocationSP", "selfdriveState"]
WHEELBASE = 2.9
MAX_NOSE = 0.35  # rad
SHOW_STATIONARY = False  # radar returns that never moved: guard rails, signs, parked cars
RADAR_ERRORS = ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
PAGE = Path(__file__).with_name("index.html")
TOKEN_FILE = Path("/data/ev6_mapbox_token")
POLICY = "default-src 'self' 'unsafe-inline'; img-src data:; frame-ancestors 'none'"
MAPBOX_POLICY = "; ".join((
  "default-src 'none'", "script-src 'self' 'unsafe-inline' 'wasm-unsafe-eval' https://api.mapbox.com/mapbox-gl-js/",
  "style-src 'self' 'unsafe-inline' https://api.mapbox.com/mapbox-gl-js/", "worker-src blob:", "img-src data: blob:",
  "connect-src 'self' https://api.mapbox.com https://events.mapbox.com", "frame-ancestors 'none'"))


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


class Snapshot:
  """Turns the latest messages into what the page draws."""
  def __init__(self, map_root, camera_to_bumper, metric, log=lambda message: None):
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
    self.last = 0.0

  def curve(self, line):
    clipped = scene.clip_curve(line.x, line.y, self.camera_to_bumper, 100.0)
    return None if clipped is None else [rounded(clipped[0], 1), rounded(clipped[1])]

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
      return dumps(out)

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
      return self.sequence, self.state, self.roads, self.geo

  def _run(self):
    source = None
    while True:
      with self.condition:
        self.condition.wait_for(lambda: self.clients > 0)
      start = time.monotonic()
      try:
        if source is None:
          source = self.make_source()
        state, roads, geo = source()
        with self.condition:
          self.sequence += 1
          self.state, self.roads, self.geo = state, roads, geo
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


def make_handler(feed):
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
        self._reply(200, "application/json", dumps({"mapbox": mapbox_token()}))
      elif self.path == "/feed":
        self._feed(False)
      elif self.path == "/feed?geo=1":
        self._feed(mapbox_token() is not None)
      else:
        self._reply(404, "text/plain")

    def _feed(self, with_geo):
      if not feed.join():
        self._reply(503, "text/plain", b"too many viewers")
        return
      try:
        self._reply(200, "text/event-stream")
        sequence, sent = -1, 0
        while True:
          last, (sequence, state, roads, geo) = sequence, feed.wait(sequence, 2.0)
          if sequence == last:
            self.wfile.write(b": waiting\n\n")
            continue
          if roads[0] != sent and roads[1]:
            self.wfile.write(b"event: roads\ndata: " + roads[1] + b"\n\n")
            sent = roads[0]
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
    snapshot = Snapshot(Paths.mapd_root(), 1.52, Params().get_bool("IsMetric"), cloudlog.warning)

    def source():
      sm.update(0)
      return snapshot.update(sm, time.monotonic()), (snapshot.roads_id, snapshot.roads_json), snapshot.geo_json
    return source

  feed = Feed(make_source, cloudlog.warning)
  while True:
    try:
      with Server(("0.0.0.0", PORT), make_handler(feed)) as server:
        server.serve_forever()
    except OSError:
      cloudlog.exception("mapweb: cannot listen")
      time.sleep(10)


if __name__ == "__main__":
  main()
