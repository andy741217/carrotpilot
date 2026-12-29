"""The car's own course: where its front points, from the GPS and the gear. navd asks for a route with it."""
import json
import time
from pathlib import Path

import numpy as np

from opendbc.car.structs import car
from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.route import local_meters

GearShifter = car.CarState.GearShifter

GPS_ACCURACY_M = 20.  # a worse fix gives no course: the first ones of a car that stands can have a speed
COURSE_SPEED = 1.5  # m/s: at and below it a GPS course means nothing
STANDS = .1  # m/s of the wheels: the yaw rate of a car that stands is noise
GEAR_S = 1.  # just after a gear change the car can still roll the other way, and the GPS speed is late
MAX_GAP_S = 2.  # between two updates
PARKED_M = 50.  # the course at the end of a drive is the course at the start of the next one, when the place is the same


def hold_course(course, bearing, speed, reverse=False, accuracy=0., turned=0.):
  """degrees from north: where the front of the car points after a GPS fix with this bearing, speed and accuracy (m). The car stands or creeps, or the
  fix is not good: the course before turns with the car; turned = degrees to the right by its yaw rate since that course, only while its wheels turn.
  None = it did not drive yet. In the first second after the gear went to or from reverse the car still rolls the other way: call it with speed 0"""
  if speed > COURSE_SPEED and accuracy <= GPS_ACCURACY_M:
    return (bearing + 180. * bool(reverse)) % 360
  return None if course is None else (course + turned) % 360


class CarCourse:
  def __init__(self, save=False):
    self.degrees: float | None = None  # hold_course, None = it did not drive yet
    self.gear = False, -np.inf  # (reverse, since when)
    self.last = -np.inf  # the last update
    self.turned = 0.  # degrees to the right since the start
    self.save = save  # one process keeps the file: navd
    self.parked = Path(Paths.comma_home() if PC else '/data') / 'navigation' / 'parked.json'
    self.parked_course = None  # the one in the file
    self.failed = False

  def look(self, sm):
    """Called on every update. An error with the file never stops the caller."""
    try:
      source, turning = latest_gps_source(sm), sm['deviceMotion'].angularVelocityDevice
      self.turn(sm[source] if source is not None else None, sm['carState'].gearShifter == GearShifter.reverse, time.monotonic(),
                abs(sm['carState'].vEgo), np.degrees(turning.z) if turning.valid else 0.)
    except Exception:
      if not self.failed:
        cloudlog.exception("navigation: the car's course failed")
      self.failed = True

  def turn(self, gps, reverse, now, speed, yaw):
    """speed: of the wheels, m/s; yaw: deg/s to the right. The GPS gives the course while the car drives. Else (into a parking space, no good fix)
    the last course turns with the car. A parked car does not turn: its last course is there again at the next start."""
    elapsed, self.last = now - self.last, now
    if reverse != self.gear[0]:
      self.gear = reverse, now
    drives = speed > STANDS
    turned = float(yaw * elapsed) if drives and elapsed < MAX_GAP_S else 0.
    self.turned += turned
    bearing, gps_speed, accuracy = (gps.bearingDeg, gps.speed, gps.horizontalAccuracy) if gps is not None else (0., 0., np.inf)
    if now - self.gear[1] <= GEAR_S:
      gps_speed = 0.
    self.degrees = hold_course(self.degrees, bearing, gps_speed, reverse, accuracy, turned)
    if accuracy > GPS_ACCURACY_M or drives:
      return
    if self.degrees is None:
      if self.parked.exists():
        longitude, latitude, course = json.loads(self.parked.read_text())
        if np.hypot(*local_meters((longitude, latitude), (gps.longitude, gps.latitude))) < PARKED_M:
          self.parked_course, self.degrees = course, (course + self.turned) % 360  # it can creep before the first good fix
    elif self.save and self.degrees != self.parked_course:
      self.parked_course = self.degrees
      self.parked.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
      with atomic_write(str(self.parked), overwrite=True) as f:
        json.dump([gps.longitude, gps.latitude, self.degrees], f)
