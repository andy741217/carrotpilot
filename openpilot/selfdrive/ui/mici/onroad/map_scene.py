"""Tilted bird's-eye scene: offline roads as a backdrop, model lanes and radar vehicles on top.

Pure geometry, no openpilot imports beyond what tells vehicles from parked cars. Ground coordinates are metres from the front bumper, forward and left positive.
"""
import math
from typing import NamedTuple

import numpy as np

from openpilot.selfdrive.car.moving import MOVING, Movers, ground_speed

EARTH = 6378137.0
GPS_TO_BUMPER = 1.52      # the device sits this far behind the front bumper
CAR_LENGTH, CAR_WIDTH = 4.6, 1.86
BEHIND, AHEAD, SIDE = -34.0, 190.0, 150.0
REAR = -64.0              # m, cars this far behind are passed on, the phone can look at them from further away
SURROUND_IDS = 2100       # first track id of car/surround_objects.py
MAX_GUESSES = 5           # cycles the front radar may guess a target before it is no longer drawn, see car/front_state.py
MAX_AGE = 0.25            # s radar may be extrapolated
MAX_ACCURACY = 15.0       # m
MAX_BEARING_ERROR = 25.0  # degrees


class Camera:
  """Fixed behind and above the car. Everything drawn must stay in front of it: forward > BEHIND."""
  def __init__(self, x, y, width, height):
    self.back, self.up, pitch = -41.0, 32.0, math.radians(35)
    self.sin, self.cos = math.sin(pitch), math.cos(pitch)
    self.focal = height * 1.5
    self.cx, self.cy = x + width * 0.5, y + height * 0.5

  def project(self, d, lat, h=0.0):
    d, lat = np.asarray(d, dtype=np.float64) - self.back, np.asarray(lat, dtype=np.float64)
    down = self.up - h
    depth = d * self.cos + down * self.sin
    return np.stack((self.cx - self.focal * lat / depth, self.cy - self.focal * (d * self.sin - down * self.cos) / depth), axis=-1).astype(np.float32)


class Vehicle(NamedTuple):
  d: float
  lat: float
  kind: str      # "front", "corner" or "lead"
  oncoming: bool


class VehicleFilter:
  """Radar also returns guard rails, signs and parked cars. A track is a vehicle once it has been seen driving, or when it is a lead."""
  def __init__(self):
    self.front = Movers(standing=math.inf)  # a car that stops ahead of us stays
    self.corner = Movers()

  def update(self, points, leads, v_ego, age, now, turn=0.0):
    """points: radar rows. leads: (d, lat). turn: our own, rad/s to the left. Returns the vehicles and the leftover stationary returns."""
    age = min(max(age, 0.0), MAX_AGE)
    vehicles = [Vehicle(d, lat, "lead", False) for d, lat in leads if math.isfinite(d) and math.isfinite(lat) and 0 < d < AHEAD]
    returns, tracks = [], []
    # The object list behind (ids from 2100) also holds the two fused side-lane tracks, which place a car less exactly
    if any(str(p.radarSource) == "corner430" and p.trackId >= SURROUND_IDS for p in points):
      points = [p for p in points if not (str(p.radarSource) == "corner430" and p.trackId < SURROUND_IDS)]
    rows, front, corner = [], [], []
    for p in points:
      key = (str(p.radarSource), p.trackId)
      if key[0] == "frontRadar" and p.trackState:
        if p.trackState >> 3 & 0xF > MAX_GUESSES:
          continue
        key += (p.trackState >> 7,)  # another target in the same slot has to be seen moving by itself
      speed = ground_speed(p.vRel, p.yRel, v_ego, turn) if math.isfinite(p.vRel) else 0.0
      rows.append((p, key, speed))
      (corner if key[0].startswith("corner") else front).append((key, speed))
    known = self.front.update(front, v_ego, now) | self.corner.update(corner, v_ego, now)
    for p, key, speed in rows:
      d = p.dRel + (p.vRel * age if math.isfinite(p.vRel) else 0.0)
      if not (REAR < d < AHEAD and abs(p.yRel) < 40):
        continue
      # The fused side-lane tracks only ever follow vehicles, also while everyone is stopped
      if key in known or (key[0] == "corner430" and p.trackId < SURROUND_IDS):
        tracks.append(Vehicle(d, p.yRel, "corner" if key[0].startswith("corner") else "front", speed < -MOVING))
      else:
        returns.append((d, p.yRel))
    # Several radars see the same car, and one car can return several points
    for t in sorted(tracks, key=lambda t: (t.kind != "front", t.d)):
      if not any(abs(t.d - v.d) < 5.0 and abs(t.lat - v.lat) < 1.7 for v in vehicles):
        vehicles.append(t)
    # Never draw another car inside our own
    vehicles = [v for v in vehicles if not (-CAR_LENGTH < v.d + CAR_LENGTH / 2 < CAR_LENGTH / 2 and abs(v.lat) < 1.2)]
    return sorted(vehicles, key=lambda v: -v.d), returns


def road_pose(gps, age):
  """(lat, lon, bearing) now, or None when the fix is too poor to place roads."""
  if not gps.hasFix or not (math.isfinite(gps.latitude) and math.isfinite(gps.longitude) and math.isfinite(gps.bearingDeg)):
    return None
  # The first fix after a cold start can be wide, and roads in the wrong place are worse than none.
  if not (gps.horizontalAccuracy <= MAX_ACCURACY and gps.bearingAccuracyDeg <= MAX_BEARING_ERROR):
    return None
  bearing = math.radians(gps.bearingDeg)
  step = max(gps.speed, 0.0) * min(max(age, 0.0), 0.5) if math.isfinite(gps.speed) else 0.0
  degree = math.radians(1) * EARTH
  return (gps.latitude + step * math.cos(bearing) / degree,
          gps.longitude + step * math.sin(bearing) / (degree * math.cos(math.radians(gps.latitude))), bearing)


class RoadFrame(NamedTuple):
  left: np.ndarray
  right: np.ndarray
  runs: list[tuple[int, int]]


class RoadPlacer:
  """Rotates roads into the car frame, easing a car that GPS puts beside its road back onto it."""
  def __init__(self):
    self.shift = 0.0

  def place(self, roads, pose, dt, lanes=None) -> RoadFrame:
    """lanes: lateral positions of the outermost (left, right) lane lines the camera sees, which must lie on the road."""
    lat, lon, bearing = pose
    degree = math.radians(1) * EARTH
    east, north = (lon - roads.lon) * degree * math.cos(math.radians(roads.lat)), (lat - roads.lat) * degree
    s, c = math.sin(bearing), math.cos(bearing)
    rotate = np.array([[s, -c], [c, s]])  # east, north -> forward, left
    origin = np.array([east, north])
    center = (roads.center - origin) @ rotate
    self.shift += (self._offset(center, roads.half, roads.spans, lanes) - self.shift) * min(1.0, dt / 1.5)
    move = np.array([-GPS_TO_BUMPER, self.shift])
    left, right = (roads.left - origin) @ rotate + move, (roads.right - origin) @ rotate + move
    d = center[:, 0]
    # both edges must be in front of the camera
    keep = (np.minimum(left[:, 0], right[:, 0]) > BEHIND) & (d < AHEAD) & (np.abs(center[:, 1]) < SIDE)
    runs = []
    for a, b in roads.spans:
      inside = np.flatnonzero(keep[a:b])
      if len(inside) < 2:
        continue
      for run in np.split(inside, np.flatnonzero(np.diff(inside) > 1) + 1):
        if len(run) > 1:
          runs.append((a + int(run[0]), a + int(run[-1]) + 1))
    return RoadFrame(left, right, runs)

  @staticmethod
  def _offset(center, half, spans, lanes=None) -> float:
    """Smallest lateral move that puts the car inside the nearest road running its way."""
    best = None
    for a, b in spans:
      p = center[a:b]
      cross = np.flatnonzero((p[:-1, 0] <= 0) != (p[1:, 0] <= 0))
      for i in cross:
        (d0, y0), (d1, y1) = p[i], p[i + 1]
        if abs(d1 - d0) < 0.93 * math.hypot(d1 - d0, y1 - y0):  # more than about 20 degrees off
          continue
        y = y0 + (y1 - y0) * -d0 / (d1 - d0)
        room = max(half[a] - CAR_WIDTH / 2 - 0.4, 0.0)
        low, high = -room, room
        if lanes is not None:
          low, high = max(low, lanes[0] - half[a]), min(high, lanes[1] + half[a])
          if low > high:  # wider than the map's road
            low = high = min(max((low + high) / 2, -room), room)
        move = min(max(y, low), high) - y
        if abs(move) < 12 and (best is None or abs(move) < abs(best)):
          best = move
    return best or 0.0


def outer_lanes(lines):
  """Lateral positions of the outermost lane lines just ahead. They keep the map from sliding under the neighbouring lane."""
  near = [-float(np.interp(8.0, line.x, line.y)) for line in lines]
  return (max(near), min(near)) if len(near) > 1 else None


def strip(d, lat, width):
  """Closed outline of a line `width` metres wide."""
  half = width / 2
  return np.concatenate((d, d[::-1])), np.concatenate((lat + half, lat[::-1] - half))


def clip_curve(xs, ys, camera_to_bumper, limit):
  """Model polyline as forward / left arrays between the bumper and `limit`."""
  x, y = np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64)
  n = min(len(x), len(y))
  d, lat = x[:n] - camera_to_bumper, -y[:n]
  good = np.isfinite(d) & np.isfinite(lat)
  d, lat = d[good], lat[good]
  if len(d) < 2 or np.any(np.diff(d) <= 0):
    return None
  at = np.concatenate(([max(0.0, d[0])], d[(d > max(0.0, d[0])) & (d < limit)], [min(limit, d[-1])]))
  if at[-1] - at[0] < 1:
    return None
  return at, np.interp(at, d, lat)


# Low-poly car: (forward from the rear bumper, half width, height) of the body and cabin outlines
def car_faces(camera, d, lat, flip=False):
  """Visible faces back to front as (shade, points). d is the end nearest the camera."""
  half = CAR_WIDTH / 2
  sill, belt, roof = 0.25, 0.92, 1.48
  cabin = (0.55, 1.15, 2.75, 3.6) if not flip else (1.0, 1.85, 3.45, 4.05)
  side = 1 if lat < 0 else -1  # the flank facing the camera
  near = lat + side * half
  if abs(lat) < half:
    side = 0

  def quad(points):
    p = np.array(points)
    return camera.project(p[:, 0], p[:, 1], p[:, 2])

  d1 = d + CAR_LENGTH
  c0, c1, c2, c3 = (d + c for c in cabin)
  inner = half * 0.82
  faces = [("shadow", quad([(d - .25, lat + half + .2, 0), (d1 + .25, lat + half + .2, 0), (d1 + .25, lat - half - .2, 0), (d - .25, lat - half - .2, 0)]))]
  if side:
    faces.append(("side", quad([(d, near, sill), (d1, near, sill), (d1, near, belt * .85), (c3, near, belt), (d, near, belt)])))
  faces.append(("rear", quad([(d, lat + half, sill), (d, lat - half, sill), (d, lat - half, belt), (d, lat + half, belt)])))
  faces.append(("top", quad([(d, lat + half, belt), (c3, lat + half, belt), (d1, lat + half * .92, belt * .85),
                             (d1, lat - half * .92, belt * .85), (c3, lat - half, belt), (d, lat - half, belt)])))
  if side:
    glass = lat + side * inner
    faces.append(("glass", quad([(c0, near, belt), (c3, near, belt), (c2, glass, roof), (c1, glass, roof)])))
  faces.append(("glass", quad([(c0, lat + half, belt), (c0, lat - half, belt), (c1, lat - inner, roof), (c1, lat + inner, roof)])))
  faces.append(("roof", quad([(c1, lat + inner, roof), (c2, lat + inner, roof), (c2, lat - inner, roof), (c1, lat - inner, roof)])))
  # lamps on the end facing the camera
  for s in (1, -1):
    faces.append(("lamp", quad([(d, lat + s * half * .95, .62), (d, lat + s * half * .55, .62), (d, lat + s * half * .55, .8), (d, lat + s * half * .95, .8)])))
  return faces
