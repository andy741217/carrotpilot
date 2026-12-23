"""What the EV6 front radar says about its own targets (bus 1, 0x210-0x21F, two per message). Display only.

The radar keeps a target that it no longer sees for up to 15 cycles and moves it on by guessing. Of the moving targets
that it guessed for more than 5 cycles in a row, only one in ten was seen again.
"""
ADDRESSES = range(0x210, 0x220)
FIRST_ID = 32     # track id of the first target in opendbc's radar_interface, the second targets follow after the first ones
MAX_AGE = 0.2     # s
EMPTY = (0, 1)    # STATE of a slot that holds nothing or something new


def pack(state, guesses, turn) -> int:
  """RadarPoint.trackState: STATE in bits 0-2, cycles guessed in a row in bits 3-6, bit 7 flips when a slot gets another target"""
  return state | guesses << 3 | turn << 7


def guesses(track_state) -> int:
  return track_state >> 3 & 0xF


def turn(track_state) -> int:
  return track_state >> 7


class FrontState:
  def __init__(self):
    self.slots = {}  # track id -> (t, STATE, guesses, turn)

  def observe(self, can_list):
    """can_list: [(t_ns, [(address, data, bus), ...]), ...]"""
    for t, frames in can_list:
      for address, data, bus in frames:
        if bus == 1 and address in ADDRESSES and len(data) == 32:
          value = int.from_bytes(data, "little")
          for second in (0, 1):
            number = FIRST_ID + address - ADDRESSES[0] + second * len(ADDRESSES)
            part = value >> second * 128
            state = part >> 52 & 7
            _, before, _, side = self.slots.get(number, (0, 0, 0, 0))
            if state in EMPTY and before not in EMPTY:
              side ^= 1
            self.slots[number] = t / 1e9, state, part >> 48 & 0xF, side

  def get(self, number, now) -> int:
    t, state, count, side = self.slots.get(number, (-1e9, 0, 0, 0))
    return pack(state, count, side) if 0 <= now - t < MAX_AGE else 0
