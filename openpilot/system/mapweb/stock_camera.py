"""What the car's own front camera sees, for the "視覺" page: the two lines of our lane (0x1B5) and which vehicles ahead are
scooters or as wide as a truck or bus (0x2BA), and its list of up to ten objects with their kind (0x180-0x184).

Only reads CAN, and only for a picture on a phone. Nothing that drives the car uses it.
Layouts: commaai/opendbc 96c175e hyundai_canfd.dbc. Checked with two drives of an EV6 at night (town, motorway) against openpilot's model, the radar
and the pictures of the C4: the lines agree up to about 40 m in town and 60 m at 105 km/h, and the three narrow vehicles were scooters.
By day (one minute in town, 2026-12-26 15:28) the lines are just as good, but 0x2BA is empty: it is made for the headlights. vehicle_types.py is for that.
The object list has no such gap by day. Six drives of an EV6 up to 45 km/h (2026-12-31): 14 of 17 scooters are about 0.6 m wide by the angles of 0x2BA, 15
of 17 cars about 1.6 m. The other five do not fit, mostly another vehicle at that angle. Its distance is off by up to 4 m. 0x2BC has their length. Kind 1
alone also stands for cars, so a truck or bus has to be long and wide as well: 13 of 22. Kind 5 stood or walked and was half a metre wide, 11 times. No
picture showed a truck or a person yet. 0x2BB has the way they point, not used: the way that a vehicle drives says it better, and it mixes up both ends.

Also reads the object lists of the corner radars (0x241-0x24F, 0x279-0x287), see Lengths, and the front radar's (0x210-0x21F), see Echoes.
Never checked: a lane change, trucks and buses: no drive had one, so LARGE in vehicle_types.py is only their usual width.
"""
import math
from collections import deque
from statistics import median

from openpilot.selfdrive.car.moving import ground_speed
from openpilot.system.mapweb.vehicle_types import Kinds

LINES, VEHICLES = 0x1B5, 0x2BA
PAINT = 0x2A4        # A-CAN, 24 bytes, 20 times a second: how the two lines are painted
OBJECTS = range(0x180, 0x185)  # A-CAN: 1 with the ESCC, 0 without. The E-CAN has another 0x180, with 8 bytes
NEXT = [a.to_bytes(4, "little") for a in (*OBJECTS[1:], 0x2BC)]
AROUND = (*range(0x241, 0x250), *range(0x279, 0x288))  # A-CAN too, 24 bytes, 20 times a second
FRONT = range(0x210, 0x220)  # A-CAN too, 32 bytes, 20 times a second
AROUND_RAW = [a.to_bytes(4, "little") for a in (*AROUND, *FRONT, PAINT)]
BUSES = (0, 1)       # E-CAN, 1 only without the ESCC. Neither LINES nor VEHICLES is on the A-CAN
LENGTHS = 0x2BC      # A-CAN, of the ten objects, in their order
KINDS = {2: "car", 3: "scooter", 5: "person"}
TRUCK = 1
LARGE = 6.0, 2.0     # m long and wide
PEOPLE = 60.0, 8.0   # m ahead and aside
SURE_PERSON = 4      # reports, about 15 a second
WINDOWS = 20         # a second. Every other one is read: the lists come 20 and 33 times a second, half of that is enough
DRIVES = 5           # motion, by the camera: our way
SURE_DRIVES = 2, 3   # reports in a row, of the radars and of the camera, that say that it drives our way
OBJECT_KEEP = 0.4    # s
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


def read_objects(raw):
  """[number, forward from the bumper, left, kind, width, motion] of the two objects of one frame, or None. See hyundai_canfd_corner_radar_180_generated.dbc"""
  return [[bits(slot, 44, 7), bits(slot, 64, 13) * 0.05, bits(slot, 78, 12) * 0.05 - 102.4, bits(slot, 60, 3), bits(slot, 51, 7) * 0.025, bits(slot, 40, 4)]
          if bits(slot, 24, 7) else None for slot in (raw & (1 << 128) - 1, raw >> 128)]  # 0: empty


class Paint:
  """How the lines beside us are painted: dashed, solid or double, white or yellow.

  Checked with 27 minutes of an EV6 (2026-12-31) and the one picture of the C4 in each: dashed, solid and double were right wherever the picture shows
  the line. White lines were never called yellow in 5 minutes where all are white, a motorway among them, but yellow ones are often called white. So a
  line is yellow once a part of the reports says so. A red line at the kerb is called solid, white or yellow.
  """
  KINDS = {0: "dashed", 1: "solid", 4: "double", 5: "double"}  # 2: nothing seen. 5 was a double line as well
  KEEP, COLOUR_KEEP = 1.0, 4.0  # s
  ENOUGH = 4.0
  YELLOW = 0.15, 0.08           # part of the reports that makes a line yellow, and white again
  JUMP = 1.5                    # m that a line moves at once when we change lanes

  def __init__(self):
    self.t = None
    self.kinds = [dict.fromkeys(("dashed", "solid", "double"), 0.0) for _ in range(2)]
    self.colours = [[0.0, 0.0], [0.0, 0.0]]  # white, yellow
    self.now = [None, None]  # (kind, yellow)

  def frame(self, t, raw):
    dt, self.t = 0.0 if self.t is None else max(t - self.t, 0.0), t
    for i in range(2):
      kind, colour, sure = self.KINDS.get(bits(raw, 40 + 4 * i, 4)), bits(raw, 48 + 4 * i, 4), bits(raw, 56 + 4 * i, 2) >= 2
      votes = self.kinds[i] = {k: v * math.exp(-dt / self.KEEP) for k, v in self.kinds[i].items()}
      colours = self.colours[i] = [v * math.exp(-dt / self.COLOUR_KEEP) for v in self.colours[i]]
      if sure and kind:
        votes[kind] += 1
        if colour in (1, 2):
          colours[colour - 1] += 1
      before = self.now[i]
      if sum(votes.values()) < self.ENOUGH:
        self.now[i] = None
        continue
      best = max(votes, key=lambda k: votes[k] * (1.3 if before and before[0] == k else 1.0))
      share = colours[1] / max(sum(colours), 1e-6)
      self.now[i] = best, share > self.YELLOW[1 if before and before[1] else 0]

  def forget(self):
    """We are in another lane"""
    self.__init__()

  def lines(self, now):
    """[left, right], each (kind, yellow) or None"""
    return list(self.now) if self.t is not None and -0.1 < now - self.t < 1.0 else [None, None]


class Lengths:
  """How long a vehicle is, once it has gone by, and where a scooter really is.

  The corner radars give the middle of a vehicle, and which side of it they see. They see one end and take 2.2 m from there to the middle, for every
  vehicle. When it goes by they see the other end, and the middle of one that is not 4.4 m long moves: a scooter's by 2 to 3 m against its speed.
  Checked with what the car's own camera calls them, in four drives of an EV6 (2026-12-31): 20 cars 4.4 m in the middle, 17 scooters 1.7 m, and 31 of
  the 37 on the right side of SHORT. All 37 came towards us. Only one that goes our way was seen: a scooter that overtook us, 1.0 and 1.4 m by the two lists.
  """
  SHORT = 3.2              # m, below it is a scooter
  HALF, OFFSET = 2.2, 2.1  # m from the end that they see to the middle, and from the middle to where the map wants the vehicle
  SCOOTER = 1.9            # m
  NEAR = 45.0              # m
  GAP, JUMP = 0.35, 4.0    # s and m between two reports, more is another one
  DONE = 0.8, 1.2          # s after it, the middle has arrived where the other end puts it
  WHERE = -20.0, 8.0       # m, where the ends change
  ASIDE = 1.2              # m, one in our own lane does not go by
  SLOWEST = 2.5            # m/s over ground
  SMOOTH = 0.35            # s

  def __init__(self):
    self.tracks = {}  # (list, number) -> [time, x, left, vx, end that is seen, drift, last reports (time, drift, end), (time, drift) of the change, length,
                      # reports in a row that say that it drives our way]
    self.shifts = {}  # number of the vehicle on the map -> [m, time]

  def frame(self, t, address, raw):
    number, x, vx = bits(raw, 24, 6), bits(raw, 64, 12, True) * 0.1, bits(raw, 87, 11, True) * 0.1
    if not number or abs(x) > self.NEAR:  # 204.7: empty
      return
    key, left, side = (address >= 0x279, number), bits(raw, 76, 11, True) * 0.1 + 0.3, bits(raw, 49, 4)
    angle = abs(bits(raw, 138, 9, True))  # 0: goes our way
    towards = angle > 90
    # +1: the end that is seen is the one further ahead, -1: the nearer to our back. 0: its side
    end = 0 if side in (0, 4, 8) or 40 < angle < 140 else 1 if (side in (1, 2, 3)) != towards else -1
    k = self.tracks.get(key)
    if k is None or not 0 < t - k[0] < self.GAP or abs(x - k[1]) > self.JUMP:
      self.tracks = {n: o for n, o in self.tracks.items() if 0 <= t - o[0] < self.GAP}
      self.tracks[key] = [t, x, left, vx, end, 0.0, deque([(t, 0.0, end)], maxlen=40), None, None, 0]
      return
    k[5] += x - k[1] - (vx + k[3]) / 2 * (t - k[0])
    k[:4] = t, x, left, vx
    # seen moving, really measured, and within 30 degrees of our way
    k[9] = k[9] + 1 if bits(raw, 58, 2) == 2 and not bits(raw, 61, 1) and bits(raw, 128, 10) * 0.1 > self.SLOWEST and angle < 30 else 0
    if end and end != k[4]:
      before = [d for at, d, e in k[6] if e == k[4] and t - at < 2.5]
      k[7] = (t, median(before[-4:]), end) if k[4] and len(before) >= 4 and self.WHERE[0] < x < self.WHERE[1] and abs(left) > self.ASIDE else None
    if end:
      k[4] = end
    k[6].append((t, k[5], end))
    if k[7] and t - k[7][0] > self.DONE[1]:
      after = [d for at, d, _ in k[6] if at - k[7][0] > self.DONE[0]]
      if len(after) >= 4 and bits(raw, 128, 10) * 0.1 > self.SLOWEST:
        k[8] = 2 * self.HALF + k[7][2] * (median(after) - k[7][1])
      k[7] = None

  def nearest(self, vehicles, now) -> list:
    """The report for each vehicle of the map, or None"""
    out = []
    for d, lat, *_ in vehicles:
      near = [(abs(d - k[1] + self.OFFSET) + abs(lat - k[2]), key) for key, k in self.tracks.items()
              if -0.1 < now - k[0] < 0.2 and abs(d - k[1] + self.OFFSET) < 2.5 and abs(lat - k[2]) < 1.0]
      # both lists have it: the one that knows its length
      out.append(self.tracks[min(near, key=lambda n: (self.tracks[n[1]][8] is None, n[0]))[1]] if near else None)
    return out

  def kinds(self, found) -> list:
    return [None if k is None or k[8] is None else "scooter" if k[8] < self.SHORT else "car" for k in found]

  def places(self, vehicles, found, targets, now) -> dict:
    """{place in the list: m that a scooter is further ahead than its report}. Only for reports of the corner radars. The radars move the middle in
    about half a second, so does this"""
    out, shifts = {}, {}
    for i, (vehicle, k, target) in enumerate(zip(vehicles, found, targets, strict=True)):
      if k is None or target.kind != "scooter" or vehicle[2:3] == ("front",):
        continue
      half = self.SCOOTER / 2
      want = self.OFFSET - half + (self.HALF - half) * k[4]
      shift, at = self.shifts.get(target.number, (want, now))
      shift += (want - shift) * min(max(now - at, 0.0) / self.SMOOTH, 1.0)
      shifts[target.number] = shift, now
      out[i] = shift
    self.shifts = shifts
    return out


class Echoes:
  """Car or scooter by how strong its echo is, for when the camera does not see it: the front radar needs no light.

  Only for what drives, ahead of us. What stands is mixed up with the roadside: there it says nothing. In four drives of an EV6 (2026-12-31), against what
  the car's own camera calls them, as it runs here: 20 scooters and 16 cars or trucks right, one car taken for a scooter, for the others it was not clear.
  LIMITS come from the same drives.
  """
  LIMITS = 20.0, -5.5, 0.0  # m, and what lies in the middle between both, nearer and farther than that. The unit may be dBsm
  CLEAR = 3.0               # so much weaker or stronger
  REPORTS, KEEP = 8, 20     # 10 a second
  DRIVES = 2.5              # m/s over ground
  FARTHEST, ASIDE = 60.0, 7.0  # m, beyond it is mostly the roadside that seems to move
  GAP, JUMP = 0.35, 2.0     # s and m between two reports, more is another one

  def __init__(self):
    self.own = 0.0, 0.0  # our speed and how fast we turn, m/s and rad/s to the left
    self.tracks = {}     # place in the list -> [time, forward, left, speed, last echoes]

  def frame(self, t, address, raw):
    for place, one in enumerate((raw & (1 << 128) - 1, raw >> 128), 2 * (address - FRONT[0])):
      state, x, y, v = bits(one, 52, 3), bits(one, 64, 12) * 0.05, bits(one, 76, 12, True) * 0.05, bits(one, 88, 14, True) * 0.01
      speed = ground_speed(v, y, *self.own)
      if state not in (3, 4) or abs(speed) < self.DRIVES or x > self.FARTHEST or abs(y) > self.ASIDE:
        self.tracks.pop(place, None)
        continue
      k = self.tracks.get(place)
      if k is None or not 0 < t - k[0] < self.GAP or abs(x - k[1] - v * (t - k[0])) > self.JUMP or k[3] * speed < 0:
        k = self.tracks[place] = [t, x, y, speed, deque(maxlen=self.KEEP)]
      k[:4] = t, x, y, speed
      if state == 3:  # 4: guessed
        k[4].append(bits(one, 56, 8, True) - (self.LIMITS[1] if x < self.LIMITS[0] else self.LIMITS[2]))

  def kinds(self, vehicles, now) -> list:
    out = []
    for d, lat, *_ in vehicles:
      near = [(abs(d - k[1]) + abs(lat - k[2]), place) for place, k in self.tracks.items() if -0.1 < now - k[0] < 0.2 and abs(d - k[1]) < 2.0 and abs(lat - k[2]) < 0.8]
      echoes = self.tracks[min(near)[1]][4] if near else ()
      mean = sum(echoes) / len(echoes) if len(echoes) >= self.REPORTS else 0.0
      out.append("scooter" if mean < -self.CLEAR else "car" if mean > self.CLEAR else None)
    return out


class StockCamera:
  def __init__(self, camera_to_bumper):
    self.camera_to_bumper = camera_to_bumper
    self.seen = [None, None]   # (time, y, angle, bend, change of bend) of the last good line at the left and right
    self.width = None          # of our lane, measured while both lines are nearer than the limit
    self.boxes, self.boxes_at, self.used = [], -1e9, -1e9
    self.kinds = Kinds()       # what is known of each vehicle, also from the picture of the C4
    self.objects, self.news = {}, False  # number -> (time, forward, left, kind)
    self.long = [0.0] * 10     # m, by the place in the list
    self.driving = {}          # number -> [time, forward, left, reports in a row that it drives our way]
    self.persons = {}          # number -> [time, forward, left, reports]
    self.echoes = Echoes()
    self.paint = Paint()
    self.lengths, self.shifts = Lengths(), {}  # the latter: as Lengths.places() returns
    self.large = []            # as scooters() returns, for trucks and buses

  def message(self, raw):
    """One serialized `can` event, dropped at once when no address is in it"""
    lines = any(a.to_bytes(4, "little") in raw for a in (LINES, VEHICLES))
    if not lines and not any(a in raw for a in (*NEXT, *AROUND_RAW)):
      return
    from openpilot.cereal import messaging
    event = messaging.log_from_bytes(raw)
    lists = not int(event.logMonoTime / 1e9 * WINDOWS) & 1
    if not lines and not lists:
      return
    for frame in event.can:
      if (frame.address in (LINES, VEHICLES, LENGTHS) or frame.address in OBJECTS) and frame.src in BUSES and len(frame.dat) == 32:
        self.frame(event.logMonoTime / 1e9, frame.address, bytes(frame.dat))
      elif frame.address in AROUND and frame.src in BUSES and len(frame.dat) == 24:
        if lists:
          self.lengths.frame(event.logMonoTime / 1e9, frame.address, int.from_bytes(bytes(frame.dat), "little"))
      elif frame.address == PAINT and frame.src in BUSES and len(frame.dat) == 24:
        if lists:
          self.paint.frame(event.logMonoTime / 1e9, int.from_bytes(bytes(frame.dat), "little"))
      elif frame.address in FRONT and frame.src in BUSES and len(frame.dat) == 32:
        if lists:
          self.echoes.frame(event.logMonoTime / 1e9, frame.address, int.from_bytes(bytes(frame.dat), "little"))

  def frame(self, t, address, data):
    raw = int.from_bytes(data, "little")
    if address in OBJECTS:
      for i, found in enumerate(read_objects(raw), 2 * (address - OBJECTS[0])):
        if found is None:
          continue
        number, x, y, kind, width, motion = found
        before = self.driving.pop(number, None)
        if motion == DRIVES and kind in (1, 2, 3):
          self.driving[number] = [t, x, y, before[3] + 1 if before and t - before[0] < OBJECT_KEEP else 1]
        name = "large" if kind == TRUCK and self.long[i] >= LARGE[0] and width >= LARGE[1] else KINDS.get(kind)
        if name == "person":
          known = self.persons.get(number)
          self.persons[number] = [t, x, y, known[3] + (t - known[0] > 0.01) if known and t - known[0] < OBJECT_KEEP else 1]
          name = None
        self.objects[number] = t, x, y, name
      self.news = True
      return
    if address == LENGTHS:
      self.long = [bits(raw, 24 + 8 * i, 8) * 0.05 for i in range(10)]
      return
    if address == VEHICLES:
      self.boxes, self.boxes_at = read_vehicles(raw), t
      return
    lines = read_lines(raw)
    for i, (quality, *line) in enumerate(lines):
      if quality in GOOD:
        if self.seen[i] is not None and t - self.seen[i][0] < 0.3 and abs(line[0] - self.seen[i][1]) > Paint.JUMP:
          self.paint.forget()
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

  def told(self, vehicles, now) -> list:
    """What the car's own camera calls each vehicle, None when it does not say. Nearest first, one object for one vehicle"""
    self.objects = {n: o for n, o in self.objects.items() if -0.1 < now - o[0] < OBJECT_KEEP}
    pairs = sorted((abs(d - x) / max(4.0, 0.12 * d) + abs(lat - y), i, n) for i, (d, lat, *_) in enumerate(vehicles) for n, (_, x, y, _) in self.objects.items()
                   if d > 0 and abs(d - x) < max(4.0, 0.12 * d) and abs(lat - y) < 1.2)
    out, taken = [None] * len(vehicles), set()
    for _, i, n in pairs:
      if out[i] is None and n not in taken:
        out[i] = self.objects[n]
        taken.add(n)
    return [o and o[3] for o in out]

  def drives(self, now) -> list:
    """(forward, left) of what the radars around us or the camera say drives our way, sooner than its way can show it"""
    self.driving = {n: o for n, o in self.driving.items() if -0.1 < now - o[0] < OBJECT_KEEP}
    return [(k[1] - Lengths.OFFSET, k[2]) for k in self.lengths.tracks.values() if k[9] >= SURE_DRIVES[0] and -0.1 < now - k[0] < 0.2] + \
           [(x, y) for t, x, y, seen in self.driving.values() if seen >= SURE_DRIVES[1] and now - t < 0.2]

  def people(self, vehicles, now) -> list:
    """[forward, left] of those on foot ahead. Not one that a vehicle of the map is as well: a rider"""
    self.persons = {n: p for n, p in self.persons.items() if -0.1 < now - p[0] < OBJECT_KEEP}
    return [[round(x, 1), round(y, 2)] for _, x, y, seen in self.persons.values() if seen >= SURE_PERSON and 0 < x < PEOPLE[0] and abs(y) < PEOPLE[1] and
            not any(abs(d - x) < 3.0 and abs(lat - y) < 1.0 for d, lat, *_ in vehicles)]

  def scooters(self, vehicles, now) -> list[int]:
    """vehicles: (forward from the bumper, left, ...). Which of them are scooters, by their place in the list. Also finds self.large"""
    self.kinds.update(vehicles, now)
    if self.news:
      self.kinds.tell(self.told(vehicles, now))
      self.news = False
    if self.boxes_at != self.used and abs(now - self.boxes_at) < 0.15:
      self.kinds.measure(self.widths(vehicles))
    self.used = self.boxes_at
    self.kinds.echo(self.echoes.kinds(vehicles, now))
    found = self.lengths.nearest(vehicles, now)
    self.kinds.pass_by(self.lengths.kinds(found))
    self.shifts = self.lengths.places(vehicles, found, self.kinds.last(), now)
    kinds = self.kinds.now()
    self.large = [i for i, kind in enumerate(kinds) if kind == "large"]
    return [i for i, kind in enumerate(kinds) if kind == "scooter"]
