"""Full-screen tilted map page. Display only: nothing here feeds control."""
import math
import time

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad import map_scene as scene
from openpilot.selfdrive.ui.mici.onroad.map_tiles import RoadLoader

MODEL_LIMIT = 100.0
KPH, MPH = 3.6, 2.2369363

BACKGROUND = (14, 17, 21)
CURB = (66, 73, 82)
ROAD = (40, 45, 52)
WHITE = rl.Color(255, 255, 255, 255)
MUTED = rl.Color(150, 160, 170, 255)
GREEN = rl.Color(70, 214, 112, 255)
AMBER = rl.Color(255, 184, 60, 255)
SHADES = {"shadow": (0, 0, 0, 90), "side": (128, 134, 142, 255), "rear": (150, 156, 164, 255), "top": (206, 211, 217, 255),
          "roof": (176, 182, 189, 255), "glass": (30, 35, 42, 255), "lamp": (226, 58, 52, 255)}
EGO = SHADES | {"side": (176, 184, 194, 255), "rear": (205, 211, 219, 255), "top": (250, 252, 255, 255), "roof": (232, 237, 243, 255)}
ONCOMING = SHADES | {"side": (84, 108, 146, 255), "rear": (104, 130, 170, 255), "top": (146, 176, 220, 255),
                     "roof": (122, 150, 192, 255), "lamp": (245, 245, 225, 255)}
DOTS = {"front": (86, 180, 233), "corner": (230, 159, 0), "lead": (70, 214, 112)}


def pack(r, g, b, a=255):
  return r | g << 8 | b << 16 | a << 24


def solid(color):
  return np.array([pack(*color)], np.uint32)


def fade(color, top=BACKGROUND):
  """Ramp from the background at the horizon to the color near the car."""
  t = np.linspace(0, 1, 256)[:, None]
  mix = np.clip(np.asarray(top) * (1 - t) + np.asarray(color) * t, 0, 255).astype(np.uint32)
  return (mix[:, 0] | mix[:, 1] << 8 | mix[:, 2] << 16 | 255 << 24).astype(np.uint32)


class MapPage:
  def __init__(self, map_root, font, font_medium, measure, camera_to_bumper, log=lambda message: None):
    self.loader = RoadLoader(map_root / "offline", log)
    self.placer = scene.RoadPlacer()
    self.filter = scene.VehicleFilter()
    self.font, self.font_medium, self.measure = font, font_medium, measure
    self.camera_to_bumper = camera_to_bumper
    self.curves = []
    self.path = None
    self.lanes = None
    self._last = 0.0
    self._ramps = {"curb": fade(CURB), "road": fade(ROAD)}

  def polygon(self, points, colors, *gradient):
    rl.cpu.target_raylib()
    rl.cpu.polygon(np.ascontiguousarray(points, dtype=np.float32), colors, *gradient)

  def text(self, label, x, y, size, color=WHITE, font=None):
    rl.draw_text_ex(font or self.font, label, rl.Vector2(x, y), size, 0, color)

  def set_model(self, model):
    """Call when modelV2 updates."""
    self.curves = []
    # Outermost lane lines just ahead. They keep the map from sliding under the neighbouring lane
    near = [-float(np.interp(8.0, lane.x, lane.y)) for lane, prob in zip(model.laneLines, model.laneLineProbs, strict=False) if prob >= 0.5 and len(lane.x)]
    self.lanes = (max(near), min(near)) if len(near) > 1 else None
    lines = [(lane, 0.14, (232, 238, 246)) for lane, prob in zip(model.laneLines, model.laneLineProbs, strict=False) if prob >= 0.5]
    lines += [(edge, 0.18, (120, 130, 142)) for edge, std in zip(model.roadEdges, model.roadEdgeStds, strict=False) if std < 1.0]
    for line, width, color in lines:
      curve = scene.clip_curve(line.x, line.y, self.camera_to_bumper, MODEL_LIMIT)
      if curve is not None:
        self.curves.append((curve, width, solid(color)))
    self.path = scene.clip_curve(model.position.x, model.position.y, self.camera_to_bumper, MODEL_LIMIT)

  def draw(self, rect, *, speed, set_speed, metric, engaged, gps, gps_age, points, radar_age, leads, blind, model_ok, v_ego):
    """speed and set_speed are in display units. gps and v_ego are None without fresh data."""
    now = time.monotonic()
    dt, self._last = min(now - self._last, 0.1), now
    camera = scene.Camera(rect.x, rect.y, rect.width, rect.height)
    rl.draw_rectangle_rec(rect, rl.Color(*BACKGROUND, 255))

    status = self._draw_roads(camera, rect, gps, gps_age, dt, model_ok)
    self._draw_rings(camera)
    self._draw_blind(camera, blind)
    if model_ok:
      if self.path is not None:
        d, lat = scene.strip(*self.path, 1.7)
        self.polygon(camera.project(d, lat), solid((52, 190, 104, 105) if engaged else (150, 160, 172, 60)))
      for (d, lat), width, color in self.curves:
        # keep far lines at least a pixel wide
        width = np.maximum(width, 1.1 * ((d - camera.back) * camera.cos + camera.up * camera.sin) / camera.focal)
        outline = np.concatenate((camera.project(d, lat + width / 2), camera.project(d, lat - width / 2)[::-1]))
        self.polygon(outline, color)

    if v_ego is not None:
      vehicles, returns = self.filter.update(points or [], leads, v_ego, radar_age, now)
    else:
      vehicles, returns = [], []
    for d, lat in returns:
      x, y = camera.project(d, lat)
      rl.draw_circle_v(rl.Vector2(float(x), float(y)), 1.8, rl.Color(86, 150, 190, 170))
    ego_drawn = False
    for v in vehicles:
      if not ego_drawn and v.d < -scene.CAR_LENGTH:
        self._car(camera, -scene.CAR_LENGTH, 0.0, EGO)
        ego_drawn = True
      self._car(camera, v.d, v.lat, ONCOMING if v.oncoming else SHADES, v.oncoming)
      x, y = camera.project(v.d + scene.CAR_LENGTH / 2, v.lat, 1.5)
      rl.draw_circle_v(rl.Vector2(float(x), float(y)), 2.5, rl.Color(*DOTS[v.kind], 255))
    if not ego_drawn:
      self._car(camera, -scene.CAR_LENGTH, 0.0, EGO)
    self._draw_hud(rect, speed, set_speed, metric, engaged, status, points is None)

  def _draw_roads(self, camera, rect, gps, age, dt, model_ok):
    pose = scene.road_pose(gps, age) if gps is not None else None
    if pose is None:
      return "NO GPS"
    self.loader.update(pose[0], pose[1])
    roads = self.loader.roads
    if roads is None:
      return "MAP LOADING" if self.loader.status in ("WAIT", "OK") else f"MAP {self.loader.status}"
    frame = self.placer.place(roads, pose, dt, self.lanes if model_ok else None)
    if not frame.runs:
      return ""
    # Curbs first, then every surface, so junctions merge into one shape
    left, right = camera.project(frame.left[:, 0], frame.left[:, 1]), camera.project(frame.right[:, 0], frame.right[:, 1])
    across = left - right
    across /= np.maximum(np.hypot(across[:, 0], across[:, 1]), 1e-3)[:, None]
    edge = np.clip((left[:, 1:2] - rect.y) / rect.height * 2.2, 0.6, 1.6)
    ty = 1.6 / rect.height
    t0 = 0.12 - rect.y * ty
    for ramp, l, r in ((self._ramps["curb"], left + across * edge, right - across * edge), (self._ramps["road"], left, right)):
      for a, b in frame.runs:
        self.polygon(np.concatenate((l[a:b], r[a:b][::-1])), ramp, 0.0, ty, t0)
    return ""

  def _draw_rings(self, camera):
    for radius in (25, 50):
      a = np.linspace(-math.pi / 2, math.pi / 2, 49)
      line = camera.project(np.cos(a) * radius, np.sin(a) * radius)
      along = np.gradient(line, axis=0)
      # constant width on screen, the ground is foreshortened too much ahead for a width in metres
      normal = np.column_stack((-along[:, 1], along[:, 0])) / np.hypot(along[:, 0], along[:, 1])[:, None] * 0.7
      self.polygon(np.concatenate((line + normal, (line - normal)[::-1])), solid((150, 162, 176, 70)))
      x, y = camera.project(radius * 0.8, -radius * 0.6)
      self.text(f"{radius} m", float(x) + 5, float(y) - 6, 13, MUTED)

  def _draw_blind(self, camera, blind):
    # Only the car's own blind spot warning is shown. No warning is not drawn as "clear".
    for active, sign in zip(blind, (1, -1), strict=True):
      if active:
        points = camera.project([-14, 2, 2, -14], [sign * 1.4, sign * 1.4, sign * 4.7, sign * 4.7])
        self.polygon(points, solid((226, 60, 60, 130)))

  def _car(self, camera, d, lat, shades, flip=False):
    for shade, points in scene.car_faces(camera, d, lat, flip):
      self.polygon(points, solid(shades[shade]))

  def _draw_hud(self, rect, speed, set_speed, metric, engaged, status, radar_off):
    x, y = rect.x + 14, rect.y + 6
    label = f"{speed:.0f}" if speed is not None else "--"
    self.text(label, x, y, 58)
    width = self.measure(self.font, label, 58).x
    self.text("km/h" if metric else "mph", x + width + 6, y + 33, 18, MUTED, self.font_medium)
    if set_speed is not None:
      box = rl.Rectangle(x, y + 60, 62, 40)
      color = GREEN if engaged else MUTED
      rl.draw_rectangle_rounded(box, 0.25, 6, rl.Color(10, 13, 17, 200))
      rl.draw_rectangle_rounded_lines_ex(box, 0.25, 6, 1.5, color)
      self.text("SET", x + 6, y + 73, 13, MUTED, self.font_medium)
      self.text(f"{set_speed:.0f}", x + 31, y + 68, 24, color)
    notes = [n for n in ("RADAR OFF" if radar_off else "", status) if n]
    for i, note in enumerate(notes):
      size = self.measure(self.font_medium, note, 16)
      self.text(note, rect.x + rect.width - size.x - 12, y + 4 + 19 * i, 16, AMBER, self.font_medium)
