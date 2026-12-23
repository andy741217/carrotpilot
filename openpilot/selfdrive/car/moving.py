"""Tells vehicles from parked cars, guard rails and signs for the displays: a vehicle has been seen driving. Display only."""
import math

MOVING = 1.5   # m/s over ground
WAY = 5.0      # m driven in one go before a target counts as a vehicle, parked cars seem to move by up to about 3 m
GAP = 0.2      # s a target may drop out while it drives that way
MEMORY = 1.0   # s a target may drop out and still be known as a vehicle
STANDING = 2.0  # s that a vehicle stands still while we drive (faster than DRIVING) until it counts as parked
DRIVING = 3.0  # m/s
STEER_TO_CURVE = math.radians(1) / (16.0 * 2.9)  # 1/m per degree of steering wheel: EV6 steer ratio and wheelbase


def turn_rate(v_ego, steering_deg) -> float:
  """rad/s to the left. carState.yawRate is always 0 on the EV6, this agrees with the car's own value in ADRV_0x51."""
  return v_ego * steering_deg * STEER_TO_CURVE


def ground_speed(v_rel, y_rel, v_ego, turn) -> float:
  """Speed along our direction. While we turn, everything beside us seems to move by turn * y_rel."""
  return v_rel + v_ego - turn * y_rel


class Movers:
  def __init__(self, standing=STANDING):
    self.standing = standing
    self.ways = {}   # key -> (m driven without a break, last seen)
    self.known = {}  # key -> (last seen, s standing while we drive)

  def update(self, targets, v_ego, now):
    """targets: (key, speed over ground). Returns the keys of those that are vehicles."""
    self.ways = {key: way for key, way in self.ways.items() if now - way[1] < GAP}
    self.known = {key: known for key, known in self.known.items() if now - known[0] < MEMORY}
    for key, speed in targets:
      if abs(speed) > MOVING:
        way, before = self.ways.get(key, (0.0, now))
        way = speed * (now - before) + (way if way * speed > 0 else 0.0)
        self.ways[key] = way, now
        if abs(way) >= WAY or key in self.known:
          self.known[key] = now, 0.0
      else:
        self.ways.pop(key, None)
        if key in self.known:
          before, standing = self.known[key]
          standing += now - before if v_ego > DRIVING else 0.0
          if standing < self.standing:
            self.known[key] = now, standing
          else:
            del self.known[key]
    return {key for key, _ in targets if key in self.known}
