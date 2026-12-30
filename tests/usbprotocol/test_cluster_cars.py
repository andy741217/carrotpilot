#!/usr/bin/env python3
import ctypes
import random
import subprocess
import tempfile
import unittest
from pathlib import Path

BOARD = Path(__file__).parents[2] / "board"
# slot: (distance start, size, lateral start, size, shown start), as in the DBC
SLOTS = {"LF": (46, 11, 64, 7, 72), "RF": (75, 11, 88, 7, 96), "LR": (139, 8, 152, 6, 160), "RR": (163, 8, 172, 6, 184)}
OWN = bytes(range(16, 24)) + b"\x00" * 24  # any other content of the ADAS unit's message


def bits(data, start, size):
  return int.from_bytes(data, "little") >> start & ((1 << size) - 1)


def put(fields, length):
  value = 0
  for start, size, v in fields:
    value |= (round(v) & ((1 << size) - 1)) << start
  return value.to_bytes(length, "little")


class TestClusterCars(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    src = """#include "cluster_cars.h"
static cars_state_t s;
void init(void) { cars_init(&s); }
void radar(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { cars_radar(&s, a, l, d, t); }
void ego(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { cars_ego(&s, a, l, d, t); }
int fill(uint8_t *d, uint8_t l, uint32_t t) { return cars_fill(&s, d, l, t); }
"""
    with tempfile.TemporaryDirectory() as d:
      subprocess.run(["cc", "-shared", "-fPIC", "-fsanitize=undefined", "-fno-sanitize-recover", "-Wall", "-Wextra", "-Werror", "-I", BOARD, "-x", "c", "-",
                      "-o", f"{d}/cars.so"], input=src, text=True, check=True)
      cls.lib = ctypes.CDLL(f"{d}/cars.so")

  def setUp(self):
    self.lib.init()
    self.now = 2**32 - 3_000_000  # the timer wraps on the way

  def around(self, address, x, y, vx):
    """x: rear bumper from our front, y: left"""
    data = put([(64, 12, (x + 2.1) * 10), (76, 11, (y - 0.3) * 10), (87, 11, vx * 10), (98, 10, 0)], 24)
    self.lib.radar(address, 24, data, self.now % 2**32)

  def ahead(self, address, x, y, vx):
    data = put([(24, 7, 100), (64, 13, x * 20), (78, 12, (y + 102.4) * 20), (91, 12, (vx + 100) * 20), (104, 10, 500)], 32)
    self.lib.radar(address, 32, data, self.now % 2**32)

  def step(self, v=20.0, steer=0.0, message=OWN, ego=True):
    """50 ms, as often as the ADAS unit sends the message. {slot: (distance, lateral)}"""
    if ego:
      self.lib.ego(0xA0, 24, put([(64 + 16 * i, 14, v * 3.6 / 0.03125) for i in range(4)], 24), self.now % 2**32)
      self.lib.ego(0x125, 16, put([(24, 16, steer * 10)], 16), self.now % 2**32)
    buf = ctypes.create_string_buffer(message, 32)
    self.changed = bool(self.lib.fill(buf, 32, self.now % 2**32))
    self.data = buf.raw
    self.now += 50_000
    return {k: (bits(self.data, a, n) / 10, bits(self.data, b, m) / 10) for k, (a, n, b, m, c) in SLOTS.items() if bits(self.data, c, 3)}

  def drive(self, seconds, objects, **kwargs):
    """objects: (list, x at the start, y, vx)"""
    out = []
    for i in range(round(seconds * 20)):
      for n, (send, x, y, vx) in enumerate(objects):
        at = x + vx * i * 0.05
        if send == "around" and -100 < at < 90:
          self.around(0x279 + n, at, y, vx)
        elif send == "ahead" and 0.2 < at < 100:
          self.ahead(0x180 + n, at, y, vx)
        elif send == "both":  # as the radars do: one list until it is ahead of us, the other from the bumper on
          if -100 < at < 60:
            self.around(0x279 + n, at, y, vx)
            self.around(0x241 + n, at + 0.4, y - 0.2, vx)
          if at > 0.3:
            self.ahead(0x180 + n, at, y, vx)
      out.append(self.step(**kwargs))
    return out

  def test_nobody(self):
    self.assertEqual(self.drive(2, []), [{}] * 40)
    self.assertFalse(self.changed)
    self.assertEqual(self.data, OWN)

  def test_overtaken_without_a_gap(self):
    for y, sides in ((3.4, ("LR", "LF")), (-3.4, ("RR", "RF"))):
      with self.subTest(y=y):
        self.setUp()
        out = self.drive(10, [("both", -30.0, y, 5.0)])
        first = next(i for i, o in enumerate(out) if o)
        self.assertLess(first, 25)
        slots = [list(o) for o in out[first:]]
        self.assertTrue(all(len(s) == 1 for s in slots), slots)  # always shown, and never twice
        self.assertEqual([s[0] for s in slots], sorted((s[0] for s in slots), key=sides.index))
        self.assertEqual({s[0] for s in slots}, set(sides))
        way = [(1 if s[0] == sides[1] else -1) * o[s[0]][0] for s, o in zip(slots, out[first:], strict=True)]
        self.assertTrue(all(-0.05 <= b - a <= 1.5 for a, b in zip(way, way[1:], strict=False)), way)
        self.assertAlmostEqual(out[-1][sides[1]][0], 19.75, delta=0.5)
        self.assertAlmostEqual(out[-1][sides[1]][1], 2.9, delta=0.2)

  def test_we_overtake(self):
    out = self.drive(8, [("both", 20.0, -3.2, -5.0)])
    names = [next(iter(o)) for o in out if o]
    self.assertEqual((names[0], names[-1]), ("RF", "RR"))
    self.assertEqual(names, sorted(names, key=("RF", "RR").index))

  def test_passes_someone_who_stays_ahead(self):
    """Both are shown until the one that passes is ahead of us, then the nearer one, without a frame in between"""
    out = self.drive(12, [("both", -20.0, 3.4, 2.5), ("ahead", 40.0, 3.4, 0.0)])
    first = next(i for i, o in enumerate(out) if "LR" in o)
    change = next(i for i, o in enumerate(out) if i > first and "LR" not in o)
    self.assertTrue(all(o["LF"][0] > 39 for o in out[first + 10:change]))
    self.assertLess(max(o["LF"][0] for o in out[change:]), 15)
    self.assertLess(out[change]["LF"][0], 1.5)

  def test_icons_do_not_shake(self):
    rng = random.Random(3)
    out = []
    for i in range(300):
      self.around(0x279, -15.0 + i * 0.02 + rng.gauss(0, 0.2), 3.6 + rng.gauss(0, 0.15), 0.4 + rng.gauss(0, 0.2))
      out.append(self.step())
    shown = [o["LR"] for o in out[60:]]
    self.assertLessEqual(len({lateral for _, lateral in shown}), 12)
    self.assertLess(sum(abs(b[1] - a[1]) for a, b in zip(shown, shown[1:], strict=False)), 1.5)
    self.assertLess(max(abs(b[0] - a[0]) for a, b in zip(shown, shown[1:], strict=False)), 0.31)
    self.assertAlmostEqual(shown[-1][0], 9.0, delta=0.4)

  def test_changes_lane_towards_us(self):
    for _ in range(60):
      self.ahead(0x180, 15.0, 5.5, 0.0)
      out = self.step()
    self.assertGreater(out["LF"][1], 4.5)
    for i in range(60):
      self.ahead(0x180, 15.0, max(5.5 - i * 0.05, 3.3), 0.0)
      out = self.step()
    self.assertLess(out["LF"][1], 3.3)

  def test_only_driving_cars(self):
    for name, x, vx in (("parked", 60.0, -20.0), ("towards us", 60.0, -35.0)):
      with self.subTest(name):
        self.setUp()
        self.assertEqual(self.drive(5, [("ahead", x, 3.4, vx)]), [{}] * 100)
    # in a bend parked cars seem to move
    self.setUp()
    turn = 15.0 * 90 * 0.000376155
    self.assertEqual(self.drive(4, [("ahead", 50.0, 6.0, -15.0 + turn * 6.0)], v=15.0, steer=90.0), [{}] * 80)

  def test_not_our_lane_nor_far_away(self):
    for x, y in ((20.0, 0.5), (20.0, 8.0), (62.0, 3.4), (-30.0, 3.4), (-3.0, 6.0)):
      with self.subTest(x=x, y=y):
        self.setUp()
        self.assertEqual(self.drive(3, [("around" if x < 0 else "ahead", x, y, 0.0)]), [{}] * 60)

  def test_nearest_and_no_flicker(self):
    out = self.drive(3, [("ahead", 30.0, 3.4, 0.0), ("ahead", 15.0, 3.4, 0.0), ("ahead", 40.0, -3.4, 0.0)])
    self.assertAlmostEqual(out[-1]["LF"][0], 15.0, delta=0.2)
    self.assertAlmostEqual(out[-1]["RF"][0], 40.0, delta=0.2)
    # two at nearly the same distance: the first one stays
    self.setUp()
    out = self.drive(4, [("ahead", 20.0, 2.0, 0.0), ("ahead", 19.0, 5.5, 0.0)])
    shown = {o["LF"][1] for o in out if o}
    self.assertEqual(len(shown), 1, shown)

  def test_gone_when_the_radar_or_the_speed_is_gone(self):
    self.assertTrue(self.drive(2, [("ahead", 20.0, 3.4, 0.0)])[-1])
    out = self.drive(1, [])
    self.assertTrue(out[2])
    self.assertFalse(any(out[8:]))
    self.setUp()
    self.assertTrue(self.drive(2, [("ahead", 20.0, 3.4, 0.0)])[-1])
    self.assertFalse(any(self.drive(1.5, [("ahead", 20.0, 3.4, 0.0)], ego=False)[12:]))

  def test_only_empty_slots_are_written(self):
    own = put([(72, 3, 2), (46, 11, 123), (64, 7, 31)], 32)
    out = self.drive(2, [("ahead", 20.0, 3.4, 0.0), ("ahead", 25.0, -3.4, 0.0)], message=own)[-1]
    self.assertEqual(out["LF"], (12.3, 3.1))
    self.assertAlmostEqual(out["RF"][0], 25.0, delta=0.2)
    mask = 0
    a, n, b, m, c = SLOTS["RF"]
    for start, size in ((a, n), (b, m), (c, 3)):
      mask |= ((1 << size) - 1) << start
    self.assertEqual((int.from_bytes(self.data, "little") ^ int.from_bytes(own, "little")) & ~mask, 0)

  def test_any_data(self):
    rng = random.Random(1)
    addresses = [*range(0x180, 0x185), *range(0x241, 0x250), *range(0x279, 0x288)]
    for _ in range(3000):
      for _ in range(30):
        n = rng.choice((8, 24, 32))
        self.lib.radar(rng.choice(addresses), n, rng.randbytes(n), self.now % 2**32)
      if rng.random() < 0.5:
        self.lib.ego(0x125, 16, rng.randbytes(16), self.now % 2**32)
        self.lib.ego(0xA0, 24, rng.randbytes(24), self.now % 2**32)
      for slot, (distance, lateral) in self.step(ego=rng.random() < 0.2, message=bytes(32)).items():
        self.assertTrue(0.4 <= distance <= (60.0 if slot[1] == "F" else 25.5))
        self.assertTrue(2.7 <= lateral <= 6.3)
      self.now += rng.choice((0, 0, 0, 10_000, 700_000))


if __name__ == "__main__":
  unittest.main()
