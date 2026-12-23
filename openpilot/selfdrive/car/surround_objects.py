"""Vehicles behind the EV6 from the corner radars' own object list (bus 1, 0x279-0x287). Display only.

15 slots at 20 Hz covering all sides out to about 90 m, one object per 24 byte message. Checked on a 20 minute drive:
positions follow the reported speed within a few cm, and ahead of the car they agree with the front radar once half a
car length is taken off, so the list gives the center of an object, measured from the front bumper.
"""
import math

ADDRESSES = range(0x279, 0x288)
SCALE = 0.1
HALF_LENGTH = 2.1     # m from the center to the rear bumper, which is what the other radar points give
LATERAL_OFFSET = 0.3  # m, puts followers at 0 and both neighbouring lanes at the same distance
MAX_AGE = 0.2         # s
BEHIND = (-60.0, -1.0)
MAX_LATERAL = 15.0
FIRST_ID = 2100       # 2000 and 2001 are the fused side-lane tracks
LAST_ID = 9999


def signed(value, start, bits):
  part = (value >> start) & ((1 << bits) - 1)
  return part - (1 << bits) if part >= 1 << (bits - 1) else part


def decode(data):
  """(x, y, vx, id) or None for an empty slot. x forward, y left."""
  value = int.from_bytes(data, "little")
  if (value >> 64) & 0x7FF == 0x7FF and (value >> 75) & 0x1FFF == 0:
    return None
  return signed(value, 64, 12) * SCALE, signed(value, 76, 11) * SCALE, signed(value, 87, 11) * SCALE, (value >> 24) & 0x3F


class SurroundObjects:
  def __init__(self):
    self.slots = {}
    self.tracks = {}  # our id -> (t, x, y, vx, radar id)
    self.next_id = FIRST_ID

  def observe(self, can_list):
    """can_list: [(t_ns, [(address, data, bus), ...]), ...]"""
    for t, frames in can_list:
      for address, data, bus in frames:
        if bus == 1 and address in ADDRESSES and len(data) == 24:
          self.slots[address] = t / 1e9, decode(data)

  def points(self, now):
    """(track id, dRel of the rear bumper, yRel, vRel). The radar reuses its ids, also within one cycle, so tracks get their own."""
    objects = [(t, *o) for t, o in self.slots.values() if o is not None and 0 <= now - t < MAX_AGE
               and BEHIND[0] < o[0] < BEHIND[1] and abs(o[1]) < MAX_LATERAL]
    old = {number: track for number, track in self.tracks.items() if now - track[0] < 2 * MAX_AGE}
    tracks = {}
    for t, x, y, vx, radar_id in objects:
      best = None
      for number, (t0, x0, y0, vx0, id0) in old.items():
        miss = math.hypot(x0 + vx0 * (t - t0) - x, y0 - y)
        if id0 == radar_id and number not in tracks and miss < 2.0 and (best is None or miss < best[0]):
          best = miss, number
      if best is None:
        number = self.next_id
        self.next_id = FIRST_ID if number >= LAST_ID else number + 1
      else:
        number = best[1]
      tracks[number] = t, x, y, vx, radar_id
    self.tracks = tracks
    return [(number, x - HALF_LENGTH, y + LATERAL_OFFSET, vx) for number, (_, x, y, vx, _) in tracks.items()]
