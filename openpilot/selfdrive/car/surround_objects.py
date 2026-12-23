"""Vehicles behind the EV6 from the corner radars' own object lists (bus 1, 0x241-0x24F and 0x279-0x287). Display only.

Two banks of 15 slots at 20 Hz covering all sides out to about 100 m, one object per 24 byte message. Checked on drives:
positions follow the reported speeds, and ahead of the car they agree with the front radar once half a car length is
taken off, so the list gives the center of an object, measured from the front bumper. The banks overlap, so doubles
are removed here. Behind us on the left 0x279-0x287 has only the last 20 m, 0x241-0x24F has overtaking cars from 60 m.
"""
import math

BANKS = (range(0x279, 0x288), range(0x241, 0x250))  # the first one wins for a car that both report
BOTH_BANKS = True     # False reads 0x279-0x287 only, as before
SCALE = 0.1
HALF_LENGTH = 2.1     # m from the center to the rear bumper, which is what the other radar points give
LATERAL_OFFSET = 0.3  # m, puts followers at 0 and both neighbouring lanes at the same distance
MAX_AGE = 0.2         # s
BEHIND = (-60.0, -1.0)
MAX_LATERAL = 15.0
SAME = (2.5, 1.5, 2.0)  # m, m, m/s between the reports of the two banks for one car
FIRST_ID = 2100       # 2000 and 2001 are the fused side-lane tracks
LAST_ID = 9999


def signed(value, start, bits):
  part = (value >> start) & ((1 << bits) - 1)
  return part - (1 << bits) if part >= 1 << (bits - 1) else part


def decode(data):
  """(x, y, vx, vy, id) or None for an empty slot. x forward, y left."""
  value = int.from_bytes(data, "little")
  if (value >> 64) & 0x7FF == 0x7FF and (value >> 75) & 0x1FFF == 0:
    return None
  return (signed(value, 64, 12) * SCALE, signed(value, 76, 11) * SCALE, signed(value, 87, 11) * SCALE,
          signed(value, 98, 10) * SCALE, (value >> 24) & 0x3F)


class SurroundObjects:
  def __init__(self, both_banks=BOTH_BANKS):
    self.banks = {address: bank for bank, addresses in enumerate(BANKS[:2 if both_banks else 1]) for address in addresses}
    self.slots = {}
    self.tracks = {}  # our id -> (t, x, y, vx, vy, (bank, radar id))
    self.next_id = FIRST_ID

  def observe(self, can_list):
    """can_list: [(t_ns, [(address, data, bus), ...]), ...]"""
    for t, frames in can_list:
      for address, data, bus in frames:
        if bus == 1 and address in self.banks and len(data) == 24:
          self.slots[address] = t / 1e9, decode(data)

  def objects(self, now):
    """Fresh objects of both banks, one entry per car: (t, x, y, vx, vy, (bank, radar id))"""
    found = ([], [])
    for address, (t, o) in self.slots.items():
      if o is not None and 0 <= now - t < MAX_AGE:
        found[self.banks[address]].append((t, *o[:4], (self.banks[address], o[4])))
    first, second = found

    def same(a, b):
      dt = a[0] - b[0]  # the banks report up to one cycle apart
      return (abs(b[1] + b[3] * dt - a[1]) < SAME[0] and abs(b[2] + b[4] * dt - a[2]) < SAME[1] and abs(b[3] - a[3]) < SAME[2])
    objects = first + [o for o in second if not any(same(p, o) for p in first)]
    return [o for o in objects if BEHIND[0] < o[1] < BEHIND[1] and abs(o[2]) < MAX_LATERAL]

  def points(self, now):
    """(track id, dRel of the rear bumper, yRel, vRel). The radar reuses its ids, also within one cycle, so tracks get their own."""
    old = {number: track for number, track in self.tracks.items() if now - track[0] < 2 * MAX_AGE}
    waiting, tracks = self.objects(now), {}
    # The same radar id in the same bank first, then cars that the other bank took over
    for takeover in (False, True):
      left = []
      for o in waiting:
        t, x, y, vx, vy, key = o
        best = None
        for number, (t0, x0, y0, vx0, vy0, key0) in old.items():
          if number in tracks or (key0[0] == key[0] or abs(vx - vx0) > SAME[2] if takeover else key0 != key):
            continue
          miss = math.hypot(x0 + vx0 * (t - t0) - x, y0 + vy0 * (t - t0) - y)
          if miss < 2.0 and (best is None or miss < best[0]):
            best = miss, number
        if best is None:
          left.append(o)
        else:
          tracks[best[1]] = o
      waiting = left
    for o in waiting:
      tracks[self.next_id] = o
      self.next_id = FIRST_ID if self.next_id >= LAST_ID else self.next_id + 1
    self.tracks = tracks
    return [(number, x - HALF_LENGTH, y + LATERAL_OFFSET, vx) for number, (_, x, y, vx, _, _) in tracks.items()]
