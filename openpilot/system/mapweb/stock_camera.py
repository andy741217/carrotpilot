"""What the car's own front camera sees, for the "視覺" page: the two lines of our lane (0x1B5) and which vehicles ahead are
scooters or as wide as a truck or bus (0x2BA).

Only reads CAN, and only for a picture on a phone. Nothing that drives the car uses it.
Layouts: commaai/opendbc 96c175e hyundai_canfd.dbc. Checked with two drives of an EV6 at night (town, motorway) against openpilot's model, the radar
and the pictures of the C4: the lines agree up to about 40 m in town and 60 m at 105 km/h, and the three narrow vehicles were scooters.
By day (one minute in town, 2026-12-26 15:28) the lines are just as good, but 0x2BA is empty: it is made for the headlights. vehicle_types.py is for that.
Never checked: a lane change, trucks and buses: no drive had one, so LARGE in vehicle_types.py is only their usual width.
"""
import math

from openpilot.system.mapweb.vehicle_types import Kinds

LINES, VEHICLES = 0x1B5, 0x2BA
BUSES = (0, 1)       # E-CAN, 1 only without the ESCC. Neither message is on the A-CAN
GOOD = (2, 3)        # quality of a line
AT_LIMIT = 2.02      # m, a line further away than 2.025 m stays at that number
ASIDE = 0.2          # m that the camera sees everything further to the right than openpilot's model does
HOLD = 1.0           # s that a line stays after the camera lost it
BEHIND = 6.0         # m of line drawn beside and behind us
REACH = (40.0, 60.0)  # m, up to 12 m/s and from 24 m/s on
WIDTH = (2.6, 4.0)   # m between the two lines, anything else is not our lane
CAMERA_BACK = 2.0    # m from the front bumper to the camera
EDGE = 24.9          # degrees, a vehicle that reaches it is cut off
FAR = 80.0           # m, the width of the same vehicle stays within about 0.15 m up to here
MOST_CODE = 10       # distance codes above mean something else
# where the 9 bits of the left edge, those of the right edge and the 4 bits of the distance code start, for ten vehicles
PLACES = ((32, 41, 59), (50, 64, 219), (73, 82, 223), (91, 100, 227), (109, 118, 231), (128, 137, 235), (146, 155, 239), (164, 173, 243),
          (182, 192, 247), (201, 210, 251))


def bits(raw, start, size, signed=False):
  value = (raw >> start) & ((1 << size) - 1)
  return value - (1 << size) if signed and value >> (size - 1) else value


def read_lines(raw):
  """(quality, y, angle, bend, change of bend) of the left and the right line, in m from the camera, right positive"""
  return [(bits(raw, a, 3), bits(raw, a + 5, 14, True) * 0.0039625, bits(raw, a + 19, 10, True) * 0.000976563, bits(raw, b, 16, True) * 1e-6,
           bits(raw, b + 16, 16, True) * 4e-9) for a, b in ((24, 64), (96, 128))]


def read_vehicles(raw):
  """(left edge, right edge, distance code), degrees, right positive"""
  out = []
  for a, b, c in PLACES:
    left, right = bits(raw, a, 9), bits(raw, b, 9)
    if left < right < 501:  # above are "not used", "default" and "error"
      out.append((left * 0.1 - 25, right * 0.1 - 25, bits(raw, c, 4)))
  return out


class StockCamera:
  def __init__(self, camera_to_bumper):
    self.camera_to_bumper = camera_to_bumper
    self.seen = [None, None]   # (time, y, angle, bend, change of bend) of the last good line at the left and right
    self.width = None          # of our lane, measured while both lines are nearer than the limit
    self.boxes, self.boxes_at, self.used = [], -1e9, -1e9
    self.kinds = Kinds()       # what is known of each vehicle, also from the picture of the C4
    self.large = []            # as scooters() returns, for trucks and buses

  def message(self, raw):
    """One serialized `can` event, dropped at once when neither address is in it"""
    if not any(a.to_bytes(4, "little") in raw for a in (LINES, VEHICLES)):
      return
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    for frame in event.can:
      if frame.address in (LINES, VEHICLES) and frame.src in BUSES and len(frame.dat) == 32:
        self.frame(event.logMonoTime / 1e9, frame.address, bytes(frame.dat))

  def frame(self, t, address, data):
    raw = int.from_bytes(data, "little")
    if address == VEHICLES:
      self.boxes, self.boxes_at = read_vehicles(raw), t
      return
    lines = read_lines(raw)
    for i, (quality, *line) in enumerate(lines):
      if quality in GOOD:
        self.seen[i] = (t, *line)
    if all(q in GOOD and abs(y) < AT_LIMIT for q, y, *_ in lines):
      width = lines[1][1] - lines[0][1]
      if WIDTH[0] < width < WIDTH[1]:
        self.width = width if self.width is None else self.width + 0.05 * (width - self.width)

  def lines(self, now, speed):
    """The left and right line as [forward from the bumper, left], or None. A line at the limit comes from the other one and the width"""
    fresh = [s if s is not None and -0.1 < now - s[0] < HOLD else None for s in self.seen]
    reach = REACH[0] + (REACH[1] - REACH[0]) * min(max((speed - 12) / 12, 0.0), 1.0)
    out = []
    for i, line in enumerate(fresh):
      if line is None:
        out.append(None)
        continue
      _, y, angle, bend, change = line
      other = fresh[1 - i]
      if abs(y) >= AT_LIMIT and self.width is not None and other is not None and abs(other[1]) < AT_LIMIT:
        estimate = other[1] + (self.width if i else -self.width)
        if abs(estimate) >= AT_LIMIT and estimate * y > 0:
          y = estimate
      xs = [-BEHIND + self.camera_to_bumper + k * (reach + BEHIND) / 16 for k in range(17)]
      # behind the camera only the direction counts, the bend was not measured there
      ys = [y - ASIDE + angle * x + (bend * x * x / 2 + change * x ** 3 / 6 if x > 0 else 0.0) for x in xs]
      out.append([[round(x - self.camera_to_bumper, 1) for x in xs], [round(-v, 2) for v in ys]])
    return out

  def widths(self, vehicles) -> list:
    """How wide each vehicle is in m, None when it is not known. A box belongs to one vehicle: of those at its angle, to the one whose
    distance goes with the code. Without this a scooter gets the distance of the car behind it"""
    out = [None] * len(vehicles)
    for left, right, code in self.boxes:
      if left < -EDGE or right > EDGE or code > MOST_CODE:
        continue
      best = None
      for i, (d, lat, *_) in enumerate(vehicles):
        if 2 < d < FAR and left - 0.4 < math.degrees(math.atan2(-lat, d + CAMERA_BACK)) < right + 0.4:
          off = abs(d - (10 * code - 2)) / max(10.0, 0.2 * d)  # the code goes up by one about every 10 m
          if off < 1 and (best is None or off < best[0]):
            best = (off, i)
      if best is not None:
        i = best[1]
        # two boxes for one vehicle: nobody knows which
        out[i] = 2 * (vehicles[i][0] + CAMERA_BACK) * math.tan(math.radians(right - left) / 2) if out[i] is None else math.nan
    return [None if w is None or math.isnan(w) else w for w in out]

  def scooters(self, vehicles, now, sizes=None) -> list[int]:
    """vehicles: (forward from the bumper, left, ...). Which of them are scooters, by their place in the list. Also finds self.large.
    sizes: what the corner radars say, for Kinds.sized"""
    self.kinds.update(vehicles, now)
    self.kinds.sized(sizes or {})
    if self.boxes_at != self.used and abs(now - self.boxes_at) < 0.15:
      self.kinds.measure(self.widths(vehicles))
    self.used = self.boxes_at
    kinds = self.kinds.now()
    self.large = [i for i, kind in enumerate(kinds) if kind == "large"]
    return [i for i, kind in enumerate(kinds) if kind == "scooter"]
