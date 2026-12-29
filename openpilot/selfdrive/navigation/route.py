"""Planar geometry for routes, and route-relative map pose and progress tracking."""
import numpy as np

from openpilot.selfdrive.modeld.parallax import routeplace

METERS_PER_DEGREE = 2 * np.pi * 6371008.8 / 360  # mean Earth radius, as Mapbox measures distances

# Training renders the map on the route rather than at the measured position:
# the ego is projected onto the route, the frame is centered there and headed along the route's tangent.
PROJECTION_WINDOW = (-30.0, 100.0)  # meters around the previous progress to search; a loop cannot capture the ego
HEADING_HALF_WINDOW = 50.0  # meters; the heading is the chord of the route this far behind and ahead


def local_meters(points, origin) -> np.ndarray:
  """Equirectangular east/north meters of (longitude, latitude) points around an origin."""
  origin = np.asarray(origin, dtype=np.float64)
  scale = np.array([METERS_PER_DEGREE * np.cos(np.radians(origin[1])), METERS_PER_DEGREE])
  return (np.asarray(points, dtype=np.float64) - origin) * scale


def nearest_segment(starts: np.ndarray, ends: np.ndarray, point) -> tuple[int, float, float]:
  """(index, fraction along it, distance) of the closest spot on the segments, in the inputs' units."""
  ab = ends - starts
  t = np.clip(((point - starts) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12), 0, 1)
  d = np.linalg.norm(starts + t[:, None] * ab - point, axis=1)
  i = int(d.argmin())
  return i, float(t[i]), float(d[i])


def cumulative_distance(route: np.ndarray) -> np.ndarray:
  """Meters along [(longitude, latitude), ...]."""
  (lon1, lat1), (lon2, lat2) = route[:-1].T, route[1:].T
  steps = np.hypot((lon2 - lon1) * np.cos(np.radians((lat1 + lat2) / 2)), lat2 - lat1) * METERS_PER_DEGREE
  return np.r_[0.0, np.cumsum(steps)]


def along_path(path: np.ndarray, point) -> tuple[float, float]:
  """(meters along a (longitude, latitude) path to a point, and the point's distance from the path):
  the path up to the start of the nearest segment, then straight to the point."""
  local, p = local_meters(path, path[0]), local_meters(point, path[0])
  segment, _, lateral = nearest_segment(local[:-1], local[1:], p)
  return float(cumulative_distance(path)[segment] + np.linalg.norm(local_meters(point, path[segment]))), lateral


def goes_along(path: np.ndarray, point, course: float, distance: float, angle: float) -> bool:
  """True when a stretch of the path within so many meters of the point runs within so many degrees of the course."""
  local = local_meters(path, point)
  steps = np.diff(local, axis=0)
  directions = np.degrees(np.arctan2(steps[:, 0], steps[:, 1]))
  same_way = np.abs((directions - course + 180) % 360 - 180) < angle
  same_way &= steps.any(axis=1)  # a point has no direction
  return bool(same_way.any() and nearest_segment(local[:-1][same_way], local[1:][same_way], np.zeros(2))[2] <= distance)


class RouteTracker:
  """Progress of the ego along a route, in meters, and the map pose at that progress."""

  def __init__(self, route: np.ndarray):
    self.route = np.asarray(route, dtype=np.float64).reshape((-1, 2))
    self.path = local_meters(self.route, self.route[0])
    self.distance = cumulative_distance(self.route)
    self.progress = -np.inf  # the first fix may land anywhere on the route
    self.sure = True  # the progress is the nearest spot, see routeplace.py
    self.course: float | None = None  # degrees, where the car points; None = not known, then the nearest spot is always the place
    self.driven = self.driven_then = 0.  # meters forward since the start: now, and at the last fix

  def look(self, course: float | None, driven: float) -> None:
    """The car's own course and its distance driven forward, before the fixes are projected."""
    self.course, self.driven = course, driven

  def project(self, longitude: float, latitude: float) -> float:
    """Advance to the nearest spot on the route within the window ahead of the previous progress, by the rule of routeplace.py."""
    near = np.flatnonzero((self.distance[1:] >= self.progress + PROJECTION_WINDOW[0]) & (self.distance[:-1] <= self.progress + PROJECTION_WINDOW[1]))
    if not len(near):  # only before the first fix, when the progress is still -inf
      near = np.arange(len(self.path) - 1)
    point = local_meters([longitude, latitude], self.route[0])
    segment, along, _ = nearest_segment(self.path[near], self.path[near + 1], point)
    segment = near[segment]
    nearest = float(self.distance[segment] + along * (self.distance[segment + 1] - self.distance[segment]))
    same_way = routeplace.goes_the_way(self.path, self.distance, nearest, self.course)
    last = (self.progress, self.sure) if np.isfinite(self.progress) else None
    self.progress, self.sure = routeplace.step(last, nearest, same_way, self.driven - self.driven_then)
    self.driven_then = self.driven
    return self.progress

  def pose(self, progress: float) -> tuple[float, float, float]:
    """(longitude, latitude, bearing) on the route at a progress, headed along the +-50m chord."""
    ends = np.clip([progress - HEADING_HALF_WINDOW, progress, progress + HEADING_HALF_WINDOW], 0, self.distance[-1])
    (lon0, lon, lon1), (lat0, lat, lat1) = (np.interp(ends, self.distance, self.route[:, axis]) for axis in (0, 1))
    bearing = np.degrees(np.arctan2((lon1 - lon0) * np.cos(np.radians(lat0)), lat1 - lat0)) % 360
    return float(lon), float(lat), float(bearing)

  def snap(self, longitude: float, latitude: float) -> tuple[float, float, float]:
    return self.pose(self.project(longitude, latitude))


# ---- What openpilot does with the next turn of a route. The phone chooses per trip how much, see navd ----
SHOW, SLOW, TURN = 0, 1, 2         # only show the way, also slow down for turns, also ask the model to turn
ASSIST = ('', 'slow', 'turn')      # NavInstruction.allManeuvers[0].type, its modifier is the angle of the corner in degrees
INSTRUCTION_AGE = 2.5              # s
PASSED = -10.0                     # m, navd goes on to the next step here
TURN_KINDS = ('turn', 'end of road', 'continue')  # a 'continue' to the left or right is a bend of the same street at a junction
SIDES = {'left': 'left', 'sharp left': 'left', 'right': 'right', 'sharp right': 'right'}
TURN_SPEED = {'left': 6.3, 'right': 6.3, 'sharp left': 4.5, 'sharp right': 4.5}  # m/s
CORNER = 15.0                      # m of the route on both sides that show the angle
CORNER_SPEEDS = 4.5, 10.0          # m/s
ROUNDABOUT_SPEED = 5.4             # m/s
SLOW_DECEL, SLOW_BRAKE = 0.7, -1.0  # m/s^2 of the planned approach, and the most that it may ask for
SETTLE = 20.0                      # m before the turn where its speed is reached
TURN_WINDOW, TURN_WINDOW_TIME = 30.0, 5.0  # m, s: how early the model is asked to turn
TURN_MIN_SPEED = 1.0               # m/s
TURNING, TURN_TIME = 45.0, 8.0     # steering wheel deg, s: how long the speed of a turn is kept once the route counts the next one
ARRIVE_SPEED = 5.6, 8.3            # m/s: 40 % of the set speed within these, 20 km/h is too slow on a fast road
ARRIVE_GONE = -30.0                # m past the destination: drive on
STOP_NEAR, STOP_SPEED = 60.0, 8.6  # m, m/s: where the right blinker means "stop here", below the speed of a lane change
IN_TURN, IN_TURN_NEAR = 25.0, 60.0  # steering wheel deg, m from the turn: too late to brake for it, only keep the speed


def signed_corner(before, after) -> float:
  """Degrees between the way into a maneuver and the way out of it, left positive. Both are lines of [longitude, latitude]."""
  corner = after[0]
  ways = []
  for line in (before[::-1], after):
    points = local_meters(line, corner)
    far = np.linalg.norm(points, axis=1) >= CORNER
    ways.append(points[np.argmax(far)] if far.any() else points[-1])
  into, out = -ways[0], ways[1]
  return float(np.degrees(np.arctan2(into[0] * out[1] - into[1] * out[0], into @ out)))


def corner_angle(before, after) -> float:
  return abs(signed_corner(before, after))


def next_turn(sm, now: float):
  """(m to the next maneuver, type, modifier, assist, corner angle or None) while a route is being followed, else None. now: monotonic seconds."""
  if not (getattr(sm, 'seen', {}).get('navInstruction') and sm.alive['navInstruction'] and sm.valid['navInstruction']):
    return None
  age = now - sm.logMonoTime['navInstruction'] / 1e9
  if not 0.0 <= age < INSTRUCTION_AGE:
    return None
  nav = sm['navInstruction']
  assist = ASSIST.index(nav.allManeuvers[0].type) if len(nav.allManeuvers) and nav.allManeuvers[0].type in ASSIST else SHOW
  angle = float(nav.allManeuvers[0].modifier) if assist and nav.allManeuvers[0].modifier.isdigit() else None
  # navd sends once a second
  return float(nav.maneuverDistance) - max(sm['carState'].vEgo, 0.0) * age, nav.maneuverType, nav.maneuverModifier, assist, angle


def approach_speed(turn) -> float | None:
  """The most speed that still suits the next turn, None when there is no reason to slow down."""
  if turn is None or turn[3] < SLOW:
    return None
  distance, kind, modifier, _, angle = turn
  speed = None
  if kind in TURN_KINDS:
    speed = TURN_SPEED.get(modifier)
    if speed is not None and angle:
      # the same corner cut the same way has a radius that goes with 1 / tan(angle / 2)
      speed = float(np.clip(TURN_SPEED['left'] / np.sqrt(np.tan(np.radians(min(angle, 170.0)) / 2)), *CORNER_SPEEDS))
  elif 'roundabout' in kind or 'rotary' in kind:
    speed = ROUNDABOUT_SPEED
  if speed is None or distance < PASSED:
    return None
  return float(np.sqrt(speed ** 2 + 2 * SLOW_DECEL * max(distance - SETTLE, 0.0)))


def requested_turn(turn, v_ego: float, stopping: bool) -> str | None:
  """'left' or 'right' when the model is to turn here. DesireHelper still waits for the driver's blinker on that side."""
  if turn is None or turn[3] < TURN or stopping or v_ego < TURN_MIN_SPEED:
    return None
  distance, kind, modifier = turn[:3]
  if kind not in TURN_KINDS or not PASSED <= distance <= max(TURN_WINDOW, TURN_WINDOW_TIME * v_ego):
    return None
  return SIDES.get(modifier)


class TurnSpeed:
  """approach_speed for the planner. navd goes on to the next maneuver halfway through a turn, the car must not speed up there."""

  def __init__(self):
    self.held, self.until = None, 0.0

  def update(self, sm, now: float) -> float | None:
    turn = next_turn(sm, now)
    speed = approach_speed(turn)
    if speed is not None and turn[0] < SETTLE:
      self.held, self.until = speed, now + TURN_TIME
    elif turn is None or turn[3] < SLOW or now > self.until or abs(sm['carState'].steeringAngleDeg) < TURNING:
      self.held = None
    if self.held is not None:
      speed = self.held if speed is None else min(speed, self.held)
    if speed is not None and abs(sm['carState'].steeringAngleDeg) > IN_TURN and (self.held is not None or turn[0] < IN_TURN_NEAR):
      speed = max(speed, float(sm['carState'].vEgo))
    return speed


class Arrival:
  """Speed towards the destination. The car only stops once the driver, who steers to the roadside, sets the right blinker for it.
  Then it stays stopped, with or without a route, until the driver presses the accelerator or takes over."""

  def __init__(self):
    self.stopping = self.dismissed = self.ready = False

  def update(self, sm, now: float) -> float | None:
    if not sm['selfdriveState'].enabled:
      self.stopping = self.ready = False
      return None
    CS, turn = sm['carState'], next_turn(sm, now)
    left, right = CS.leftBlinker and not CS.rightBlinker, CS.rightBlinker and not CS.leftBlinker
    speed = None
    if turn is not None:
      distance, kind, _, assist, _ = turn
      if kind != 'arrive' or assist < SLOW or distance > IN_TURN_NEAR * 5:
        self.dismissed = self.ready = False
      elif distance >= ARRIVE_GONE:
        slow = np.clip(0.4 * CS.vCruise / 3.6, *ARRIVE_SPEED)
        speed = float(np.sqrt(slow ** 2 + 2 * SLOW_DECEL * max(distance - SETTLE, 0.0)))
        self.ready |= not CS.rightBlinker  # the blinker of the last turn does not count
        if self.ready and right and distance < STOP_NEAR and TURN_MIN_SPEED < CS.vEgo < STOP_SPEED and not self.dismissed:
          self.stopping = True

    if CS.gasPressed and (self.stopping or speed is not None and CS.vEgo > speed - 1.0) or self.stopping and left and CS.vEgo > TURN_MIN_SPEED:
      self.stopping, self.dismissed = False, True
    return 0.0 if self.stopping else None if self.dismissed else speed
