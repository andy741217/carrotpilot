"""The vehicles of the vision page out of allAround: each with its number, so that it glides from ahead to behind as one and the same, with what it is, and
the parked ones at the roadside. Display only."""
import math

from openpilot.selfdrive.car.all_around import AXLE, CAMERA, SCOOTER, TRUCK
from openpilot.selfdrive.car.around import REAR

MOVING = 2.0                # m/s over the ground
WAY, WAY_PARKED = 3.0, 6.0  # m that it takes to have driven, for one that was parked
SEEMS = 0.5                 # of our speed: the camera's distances are wrong by a share, so to it alone parked cars seem to drive along with us
LEAD = 5.0, 1.7             # m between the lead and its vehicle in the list
LONG = 6.0                  # m, the camera calls cars trucks too, so a large one has to be long as well
AHEAD, BEHIND, ASIDE = 120.0, -64.0, 40.0
INSIDE = 2.3, 1.2           # m, never draw another one in our own
STILL_BEHIND, STILL_KEEP = -40.0, 60.0  # m and s that a parked one stays that nobody sees any more
STILL_SAME = 3.5, 1.5       # m, closer than this it is the same one again
STILL_ROOM = 4.0            # m between two parked cars in a row, nearer than this it is one seen twice
STRAIGHT = 0.06             # rad/s
STILL_SEEN, STILL_MOST = 6, 30  # times, and how many
CALM = 0.05                 # of the way to what is measured, at the least: parked cars have to stand still on the page
BRAKES, RELEASES = -1.0, -0.4  # m/s^2
STANDS, GOES = 0.6, 1.2     # m/s
ACROSS = 2.5, 0.5           # m/s, and the share of it to the side


class Traffic:
  def __init__(self):
    self.x = self.y = self.yaw = 0.0
    self.last, self.straight = None, True
    self.drove, self.lit, self.parked = {}, set(), {}  # number -> m driven; numbers; number -> [x, y, yaw, kind, length, last seen, times]

  def move(self, v_ego, turn, now):
    dt = 0.0 if self.last is None else now - self.last
    self.last = now
    if not 0.0 <= dt < 0.5:
      self.parked, dt = {}, 0.0
    middle = self.yaw + turn * dt / 2
    self.x += v_ego * dt * math.cos(middle)
    self.y += v_ego * dt * math.sin(middle)
    self.yaw += turn * dt
    self.straight = abs(turn) < STRAIGHT
    return dt

  def update(self, vehicles, leads, v_ego, turn, now):
    """vehicles: of allAround. leads: (d, lat) of the cars that openpilot follows. Returns [(number, m to its rear, m to the left, what, comes towards us, parked,
    speed along our way or None, angle or None, brakes, openpilot follows it)], with the farthest first"""
    dt = self.move(v_ego, turn, now)
    out, here = [], set()
    seems = max(MOVING, SEEMS * v_ego)
    for k in vehicles:
      if not k.sure or not math.isfinite(k.x + k.y + k.ahead + k.left):
        continue
      speed = math.hypot(k.ahead, k.left)
      here.add(k.number)
      way, drives = self.drove.get(k.number, 0.0), False
      if k.sources:
        drives = speed > (seems if k.sources == CAMERA else MOVING)
        way = way + speed * dt if drives else max(way - MOVING * dt, 0.0) if way < WAY else way
      self.drove[k.number] = way
      what = "scooter" if k.kind == SCOOTER else "large" if k.kind == TRUCK and k.length > LONG else "sedan" if k.kind else None
      if way < (WAY_PARKED if k.number in self.parked else WAY):
        if k.kind and k.sources and (not drives or k.number in self.parked):
          self.park(k, what, now)
        continue
      self.parked.pop(k.number, None)
      out.append(self.row(k, what, speed))
    self.drove = {number: way for number, way in self.drove.items() if number in here}
    self.lit &= here

    for i, (d, lat) in enumerate(leads):
      near = [(abs(q[1] - d) + 2 * abs(q[2] - lat), j) for j, q in enumerate(out) if abs(q[1] - d) < LEAD[0] and abs(q[2] - lat) < LEAD[1]]
      if near:
        j = min(near)[1]
        out[j] = (*out[j][:9], True)
      else:
        out.append((-1 - i, d, lat, None, False, False, None, None, False, True))

    out += self.standing(out, now)
    out = [q for q in out if BEHIND < q[1] < AHEAD and abs(q[2]) < ASIDE and not (abs(q[1] + 2 * INSIDE[0]) < INSIDE[0] and abs(q[2]) < INSIDE[1])]
    return sorted(out, key=lambda q: -q[1])

  def row(self, k, what, speed):
    toward = k.ahead < -1.5
    if not toward and (speed < STANDS or k.accel < BRAKES):
      self.lit.add(k.number)
    elif toward or (k.accel > RELEASES and speed > GOES):
      self.lit.discard(k.number)
    # one that comes across or turns points where it goes. The others follow the road, which is calmer
    angle = math.remainder(math.atan2(k.left, k.ahead) - (math.pi if toward else 0.0), 2 * math.pi) if speed > ACROSS[0] and abs(k.left) > ACROSS[1] * speed else None
    return k.number, k.x - REAR, k.y, what, toward, False, k.ahead, angle, k.number in self.lit, False

  def park(self, k, what, now):
    c, s = math.cos(self.yaw), math.sin(self.yaw)
    x, y = self.x + (k.x + AXLE) * c - k.y * s, self.y + (k.x + AXLE) * s + k.y * c
    p = self.parked.get(k.number)
    if p is None:
      # the same one under a new number
      again = next((n for n, o in self.parked.items() if now - o[5] > 0.2 and math.hypot(o[0] - x, o[1] - y) < STILL_SAME[0] and
                    abs(-(o[0] - x) * s + (o[1] - y) * c) < STILL_SAME[1]), None)
      if again is not None:
        p = self.parked[k.number] = self.parked.pop(again)
      else:
        self.parked[k.number] = [x, y, self.yaw, what, k.length, now, 1]
        return
    p[6] += 1
    gain = max(1.0 / p[6], CALM)
    p[0], p[1], p[3], p[5] = p[0] + gain * (x - p[0]), p[1] + gain * (y - p[1]), what or p[3], now
    if self.straight:  # it stands along the road, and we drive along it too
      p[2] += CALM * math.remainder(self.yaw - p[2], 2 * math.pi)

  def standing(self, others, now):
    c, s, out = math.cos(self.yaw), math.sin(self.yaw), []
    for number, p in list(self.parked.items()):
      dx, dy = p[0] - self.x, p[1] - self.y
      d, lat = dx * c + dy * s - AXLE - REAR, dy * c - dx * s
      if d < STILL_BEHIND or now - p[5] > STILL_KEEP or (now - p[5] > 1.0 and d > 20.0):
        del self.parked[number]
      elif p[6] >= STILL_SEEN and not any(abs(q[1] - d) < STILL_SAME[0] and abs(q[2] - lat) < STILL_SAME[1] for q in others):
        out.append((number, d, lat, p[3], False, True, 0.0, math.remainder(p[2] - self.yaw, 2 * math.pi), False, False))
    kept = []
    for q in sorted(out, key=lambda q: abs(q[1])):
      if q[3] == "scooter" or not any(abs(q[1] - o[1]) < STILL_ROOM and abs(q[2] - o[2]) < STILL_SAME[1] and o[3] != "scooter" for o in kept):
        kept.append(q)
    return kept[:STILL_MOST]
