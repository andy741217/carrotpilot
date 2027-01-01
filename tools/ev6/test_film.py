"""The exam for all_around.py: what the film of a drive shows has to be in the list, and what it does not show must not.

film/motorway_night.radar (zstd): the radars, the objects of the car's camera, speed and steering wheel of 22 s on 2027-01-01, by night on a motorway. No places and
no pictures. Before it was written down, each box was laid over the film: the real ones have tail lamps in it, at the false ones is nothing. Change the
places below only after looking at a film again. Another drive: one more file, and its lists.
"""
import struct
import unittest
from pathlib import Path

import numpy as np
import zstandard

from openpilot.selfdrive.car.all_around import SIZES, AllAround

# (s, m ahead to its middle, m to the left)
REAL = {
  "the one that we overtook": ((58.0, 31.2, 0.0), (61.2, 31.7, -2.5), (64.4, 31.5, -3.7), (67.6, 28.9, -3.4), (70.8, 27.4, -3.5), (74.0, 24.7, -3.5)),
  "first on the slip road": ((58.0, 51.0, -9.1), (59.9, 48.5, -13.3), (60.9, 46.9, -17.7), (61.8, 46.4, -19.6), (62.8, 44.7, -23.3), (63.7, 42.3, -25.8)),
  "second on the slip road": ((62.2, 77.5, -29.5), (62.6, 75.5, -31.2), (63.0, 73.3, -32.6), (63.4, 71.2, -33.6)),
  "truck at the right": ((68.0, 68.1, -7.1), (69.5, 60.6, -6.9), (71.1, 52.3, -7.0), (72.8, 43.7, -8.6), (74.4, 35.3, -7.6)),
  "van at the right": ((91.1, 51.8, -7.1), (92.5, 37.5, -7.3), (94.0, 22.4, -6.7), (95.5, 8.1, -7.1), (96.3, 0.3, -7.1)),
  "behind the van": ((91.1, 89.7, -6.6), (92.5, 73.7, -6.9), (94.0, 56.9, -7.3), (95.5, 41.1, -7.7), (96.3, 33.7, -7.5)),
}
FALSE = {
  "echo of the second on the slip road": ((59.6, 86.9, -20.2), (60.1, 85.6, -20.9), (60.6, 84.4, -21.7), (61.1, 83.6, -21.6), (61.6, 82.7, -20.9)),
  "another echo of it": ((60.5, 83.7, -24.9), (61.4, 81.6, -24.7), (62.3, 79.1, -24.1), (63.2, 75.8, -24.3)),
  "the truck once more": ((68.8, 63.5, -9.8), (70.9, 52.8, -10.5), (73.1, 40.7, -15.9)),
  "beside the van": ((93.2, 34.2, -10.4), (93.8, 28.1, -10.6), (94.5, 21.5, -11.3), (95.2, 15.2, -12.0)),
}
NEAR = 4.0, 1.4  # m along and across


def film(name):
  """[(s, [(number, x, y)] of those that count)] at the times at which the car made its list"""
  raw = zstandard.ZstdDecompressor().decompress((Path(__file__).with_name("film") / name).read_bytes())
  out, at, around, before, speed, now = [], 0, AllAround(), {}, None, 0.0
  while at < len(raw):
    kind, at = raw[at:at + 1], at + 1
    if kind == b"N":  # a gap in the film
      around, before = AllAround(), {}
      continue
    ms, = struct.unpack_from("<I", raw, at)
    at += 4
    if kind == b"S":
      v, angle = struct.unpack_from("<Hh", raw, at)
      speed, at = (v / 100, angle / 10), at + 4
    elif kind == b"C":
      now, count, at = ms / 1000, raw[at], at + 1
      for _ in range(count):
        address, = struct.unpack_from("<H", raw, at)
        size = SIZES[address]
        data = bytes(a ^ b for a, b in zip(raw[at + 2:at + 2 + size], before.get(address, bytes(size)), strict=True))
        before[address], at = data, at + 2 + size
        around.frame(now, address, data)
    elif speed is not None:
      around.step(now, *speed)
      out.append((ms / 1000, [(k.number, k.x, k.y) for k in around.vehicles if k.sure()]))
  return out


class TestFilm(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.film = film("motorway_night.radar")

  def seen(self, places):
    """The numbers that are there, one or None for each moment"""
    t, x, y = zip(*places, strict=True)
    out = []
    for now, vehicles in self.film:
      if t[0] <= now <= t[-1]:
        px, py = np.interp(now, t, x), np.interp(now, t, y)
        out.append(next((number for number, a, b in vehicles if abs(a - px) < NEAR[0] and abs(b - py) < NEAR[1]), None))
    return out

  def test_length(self):
    self.assertGreater(len(self.film), 430)

  def test_who_is_in_the_film_is_in_the_list(self):
    for name, places in REAL.items():
      seen = self.seen(places)
      self.assertGreater(sum(n is not None for n in seen), 0.97 * len(seen), name)
      self.assertEqual(len(set(seen) - {None}), 1, name)  # with one number

  def test_who_is_not_in_the_film_is_not_in_the_list(self):
    for name, places in FALSE.items():
      seen = self.seen(places)
      self.assertLess(sum(n is not None for n in seen), 0.05 * len(seen), name)


if __name__ == "__main__":
  unittest.main()
