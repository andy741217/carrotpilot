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
  def setUpClass(cls, defines=()):
    src = """#include "cluster_cars.h"
static cars_state_t s;
void init(void) { cars_init(&s); }
void radar(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { cars_radar(&s, a, l, d, t); }
void ego(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { cars_ego(&s, a, l, d, t); }
void op(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { cars_openpilot(&s, a, l, d, t); }
int fill(uint8_t *d, uint8_t l, uint32_t t) { return cars_fill(&s, d, l, t); }
"""
    with tempfile.TemporaryDirectory() as d:
      subprocess.run(["cc", "-shared", "-fPIC", "-fsanitize=undefined", "-fno-sanitize-recover", "-Wall", "-Wextra", "-Werror", *defines, "-I", BOARD, "-x", "c", "-",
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

  def front(self, address, x, y, vx, state=3, place=0):
    b = 128 * place
    self.lib.radar(address, 32, put([(52 + b, 3, state), (64 + b, 12, x * 20), (76 + b, 12, (y - 0.25) * 20), (88 + b, 14, vx * 100)], 32), self.now % 2**32)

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

  def openpilot(self, steers=True, lead=None):
    """lead: (distance, m to the left)"""
    self.lib.op(0x12A, 16, put([(52, 1, steers)], 16), self.now % 2**32)
    fields = [(24, 11, 2046), (47, 9, 200)] if lead is None else [(24, 11, lead[0] * 10), (47, 9, (20 - lead[1]) * 10), (108, 3, 2)]
    self.lib.op(0x1A0, 32, put(fields, 32), self.now % 2**32)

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

  def test_side_moves_continuously_not_in_a_step(self):
    # established in the next lane, then the measurement moves 0.8 m to the side at once
    for _ in range(60):
      self.ahead(0x180, 15.0, 3.4, 0.0)
      out = self.step()
    before = out["LF"][1]
    laterals = []
    for _ in range(60):
      self.ahead(0x180, 15.0, 4.2, 0.0)
      laterals.append(self.step()["LF"][1])
    # it starts moving right away, in small steps, and settles at the new place
    self.assertGreater(laterals[9], before)
    self.assertLessEqual(max(abs(b - a) for a, b in zip([before, *laterals], laterals, strict=False)), 0.11)
    self.assertAlmostEqual(laterals[-1], 3.7, delta=0.15)

  def test_near_side_jitter_does_not_move_the_icon(self):
    for _ in range(60):
      self.ahead(0x180, 5.0, 3.4, 0.0)
      out = self.step()
    before = out["LF"][1]
    for i in range(40):
      self.ahead(0x180, 5.0, 3.4 + (0.12 if i % 2 else -0.12), 0.0)
      self.assertEqual(self.step()["LF"][1], before)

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

  def test_lane_as_openpilot_wrote_it(self):
    # (degrees, raw bend, to the right), as create_camera_scc_messages in opendbc has them
    for steer, bend, right in ((0, 0, 0), (1, 0, 0), (9, 3, 0), (-9, 2, 1), (300, 15, 0), (-300, 14, 1)):
      with self.subTest(steer=steer):
        self.setUp()
        self.openpilot()
        self.step(steer=steer, message=bytes(32))
        self.assertEqual((bits(self.data, 208, 4), bits(self.data, 212, 1), bits(self.data, 32, 3)), (bend, right, 1))
    self.openpilot(steers=False)
    self.step(steer=60, message=bytes(32))
    self.assertEqual((bits(self.data, 208, 5), bits(self.data, 32, 3)), (0, 0))
    # a lamp or a message of the ADAS unit stays
    self.openpilot()
    self.step(message=put([(32, 3, 4)], 32))
    self.assertEqual(bits(self.data, 32, 3), 4)
    # and without openpilot everything does
    self.now += 300_000
    self.step(steer=60)
    self.assertEqual(self.data, OWN)

  def test_lead_that_changes_lanes_is_shown_once(self):
    cars = [("ahead", 20.0, 2.0, 0.0), ("ahead", 22.0, -3.4, 0.0)]
    for lead, shown in (((21.0, 2.0), {"RF"}), ((21.0, 0.0), {"LF", "RF"}), ((35.0, 2.0), {"LF", "RF"}), ((21.0, -3.0), {"LF"}), (None, {"LF", "RF"})):
      with self.subTest(lead=lead):
        self.setUp()
        self.drive(1.5, cars)
        self.ahead(0x180, 20.0, 2.0, 0.0)
        self.ahead(0x181, 22.0, -3.4, 0.0)
        self.openpilot(lead=lead)
        self.assertEqual(set(self.step()), shown)

  def test_the_empty_slots_with_hda_on_and_hardly_any_speed(self):
    own = put([(start, 3, 4) for *_, start in SLOTS.values()], 32)  # as recorded, no distance in any of them
    self.drive(2, [("ahead", 20.0, 3.4, 0.0)], message=own)
    self.assertEqual((bits(self.data, 72, 3), bits(self.data, 96, 3)), (1, 4))
    self.assertAlmostEqual(bits(self.data, 46, 11) / 10, 20.0, delta=0.3)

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

  def test_from_the_adas_units_car_to_ours_it_slides(self):
    own = put([(72, 3, 1), (46, 11, 235), (64, 7, 45)], 32)
    out = []
    for i in range(140):
      self.ahead(0x180, 20.0, 3.4, 0.0)
      # theirs is there from the start, ours after it has been seen driving; then theirs goes away and comes back
      out.append(self.step(message=own if i % 50 < 40 else OWN)["LF"])
    self.assertAlmostEqual(out[0][0], 23.5)
    self.assertAlmostEqual(out[-1][0], 20.0, delta=0.2)
    self.assertLess(max(abs(b[0] - a[0]) for a, b in zip(out, out[1:], strict=False)), 0.6)
    self.assertLess(max(abs(b[1] - a[1]) for a, b in zip(out, out[1:], strict=False)), 0.3)

  def test_what_the_adas_unit_loses_for_a_moment(self):
    near, far = (put([(72, 3, 1), (46, 11, x), (64, 7, 30)], 32) for x in (123, 300))
    self.assertEqual([self.step(message=near)["LF"][0] for _ in range(10)], [12.3] * 10)
    self.assertEqual([self.step(message=far)["LF"][0] for _ in range(4)], [12.3] * 4)  # the one behind it
    self.assertEqual([self.step().get("LF", (0,))[0] for _ in range(4)], [12.3] * 4)   # nobody
    self.assertEqual([self.step(message=far)["LF"][0] for _ in range(20)][-1], 30.0)
    self.assertEqual([self.step() for _ in range(12)][-1], {})

  def test_a_car_that_moves_over_stays_until_openpilot_shows_it_ahead(self):
    for sign, slot in ((1, "LF"), (-1, "RF")):
      for takes in (True, False):
        with self.subTest(slot=slot, takes=takes):
          self.setUp()
          out = []
          for i in range(140):
            y = sign * (3.4 if i < 60 else max(3.4 - (i - 60) * 0.06, 0.0))
            self.ahead(0x180, 20.0, y, 0.0)
            self.openpilot(lead=(20.0, 0.0) if takes and i >= 110 else None)
            out.append(slot in self.step())
          self.assertTrue(all(out[40:110 if takes else 105]))
          self.assertFalse(any(out[112:] if takes else out[135:]))

  def test_the_radars_know_the_distance_better_than_the_camera(self):
    out = []
    for i in range(400):
      at = 35 + i * 0.02
      if not 160 < i < 220:  # for three seconds only the camera has it
        self.around(0x279, at, 3.4, 0.4)
      self.ahead(0x180, at + 4.8, 3.2, 0.9)
      out.append((at, self.step().get("LF")))
    shown = [(at, icon[0]) for at, icon in out if icon]
    self.assertGreater(len(shown), 370)
    self.assertLess(max(abs(icon - at) for at, icon in shown), 1.6)
    self.assertLess(max(abs(b[1] - a[1]) for a, b in zip(shown, shown[1:], strict=False)), 0.4)

  def test_the_camera_alone_then_the_radars(self):
    out = []
    for i in range(200):
      if i > 80:
        self.around(0x279, 35, 3.4, 0.0)
      self.ahead(0x180, 40, 3.4, 0.0)
      out.append(self.step(v=20).get("LF"))
    self.assertTrue(all(out[40:]))  # without a gap
    self.assertAlmostEqual(out[79][0], 40, delta=0.3)
    self.assertAlmostEqual(out[130][0], 35, delta=0.3)
    self.assertLess(max(abs(b[0] - a[0]) for a, b in zip(out[40:], out[41:], strict=False)), 1.0)

  def test_two_cars_ahead_stay_two(self):
    out = self.drive(5, [("around", 20.0, 3.4, 0.0), ("ahead", 23.0, 3.4, 0.0), ("around", 33.0, 3.4, 0.0), ("ahead", 36.0, 3.4, 0.0)])
    self.assertTrue(all(abs(o["LF"][0] - 20) < 0.5 for o in out[40:]))

  def pass_by(self, vx, length, kind):
    """What the radars really give: 2.2 m from the end that they see. [place, where the rear of the icon is against that of the vehicle]"""
    out, guess, start = [], None, 24.0 if vx < 0 else -20.0
    for i in range(round(44 / abs(vx) * 20)):
      middle = start + vx * i * 0.05
      ahead = middle > -2
      want = middle + (2.2 - length / 2) * (1 if ahead else -1)
      guess = want if guess is None else guess + vx * 0.05 + 0.15 * (want - guess - vx * 0.05)
      raw = [(49, 4, 7 if ahead else 1), (64, 12, guess * 10), (76, 11, 31), (87, 11, vx * 10), (98, 10, 0), (138, 9, 0)]
      self.lib.radar(0x241, 24, put(raw, 24), self.now % 2**32)
      if middle - length / 2 > 3:
        self.lib.radar(0x180, 32, put([(24, 7, 35), (60, 3, kind), (64, 13, (middle - length / 2) * 20), (78, 12, (3.4 + 102.4) * 20),
                                       (91, 12, (vx + 100) * 20), (104, 10, 500)], 32), self.now % 2**32)
      icons = self.step()
      for slot, sign in (("LF", 1), ("LR", -1)):
        if slot in icons and icons[slot][0] > 0.5:
          out.append((middle, sign * icons[slot][0] - (middle - length / 2)))
    return out

  def test_the_icon_of_a_scooter_stays_on_it(self):
    for vx in (-3.0, -6.0):
      self.setUp()
      off = [o for _, o in self.pass_by(vx, 1.9, 3)][20:]
      self.assertGreater(len(off), 80)
      self.assertLess(max(map(abs, off)), 1.0, vx)
      self.assertLess(abs(off[-1]), 0.4)
      self.setUp()
      plain = [o for _, o in self.pass_by(vx, 1.9, 2)][20:]  # called a car: as before
      self.assertGreater(max(plain) - min(plain), 2.0)

  def test_a_scooter_that_overtakes_us(self):
    off = self.pass_by(3.0, 1.9, 3)  # known only once it is ahead
    self.assertLess(abs(off[-1][1]), 0.4)

  def test_a_car_is_not_moved(self):
    for vx in (-4.0, 4.0):
      self.setUp()
      self.assertLess(max(abs(o) for _, o in self.pass_by(vx, 4.4, 2)[10:]), 0.6)

  def test_known_sooner_when_the_radar_says_that_it_drives(self):
    def first(motion, vx=-6.0, heading=0, coasting=0, v=10.0):
      self.setUp()
      for i in range(60):
        fields = [(49, 4, 7), (58, 2, motion), (61, 1, coasting), (64, 12, (20 + vx * i * 0.05) * 10), (76, 11, 31), (87, 11, vx * 10), (98, 10, 0),
                  (128, 10, abs(v + vx) * 10), (138, 9, heading)]
        self.lib.radar(0x241, 24, put(fields, 24), self.now % 2**32)
        if "LF" in self.step(v=v):
          return i
    self.assertLess(first(2), 9)            # 4 m/s over ground: 5 m take 25 steps
    self.assertGreater(first(1), 20)
    self.assertGreater(first(2, coasting=1), 20)
    self.assertIsNone(first(2, vx=-9.9))    # it stands, whatever the radar says
    self.assertIsNone(first(2, vx=-16.0, heading=180))  # towards us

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
      for address, n in ((0x12A, 16), (0x1A0, 32)):
        if rng.random() < 0.3:
          self.lib.op(address, n, rng.randbytes(n), self.now % 2**32)
      for slot, (distance, lateral) in self.step(ego=rng.random() < 0.2, message=bytes(32)).items():
        self.assertTrue(0.4 <= distance <= (60.0 if slot[1] == "F" else 25.5))
        self.assertTrue(2.7 <= lateral <= 6.3)
      self.now += rng.choice((0, 0, 0, 10_000, 700_000))


class TestSmooth(TestClusterCars):
  """Each of the four places: (slot, x, side)"""
  PLACES = (("LF", 20.0, 1), ("RF", 20.0, -1), ("LR", -15.0, 1), ("RR", -15.0, -1))

  def follow(self, path, vx=0.0):
    """path: (x, y) every 50 ms, None: the radar sees nothing. Its shown slots"""
    out = []
    for at in path:
      if at is not None:
        (self.ahead if at[0] > 0 else self.around)(0x180 if at[0] > 0 else 0x279, *at, vx)
      out.append(self.step())
    return out

  def test_car_on_the_line_does_not_blink(self):
    for slot, x, side in self.PLACES:
      self.lib.init()
      out = self.follow([(x, side * 3.0)] * 40 + [(x, side * (1.4 + 0.25 * (-1) ** (i // 15))) for i in range(200)])
      self.assertTrue(all(slot in m for m in out[40:]), slot)

  def test_car_that_is_there_for_a_moment_is_not_shown(self):
    for slot, x, side in self.PLACES:
      self.lib.init()
      out = self.follow([(x, side * 0.5)] * 40 + [(x, side * 2.5)] * 4 + [(x, side * 0.5)] * 40)
      self.assertFalse(any(slot in m for m in out), slot)

  def test_found_again_goes_on_from_where_it_was(self):
    for slot, x, side in self.PLACES:
      self.lib.init()
      out = self.follow([(x, side * 3.5)] * 60 + [None] * 8 + [(x + 2.5, side * 3.5)] * 60)
      shown = [m[slot][0] for m in out if slot in m]
      self.assertLess(max(abs(b - a) for a, b in zip(shown, shown[1:], strict=False)), 0.8, slot)
      self.assertAlmostEqual(shown[-1], abs(x + 2.5), delta=0.2)

  def test_echo_that_slides_along_the_car_while_it_passes(self):
    # 4 m/s faster than us, but the place that the radar reports stands still for a while beside us and then catches up at once
    for side, front, rear in ((1, "LF", "LR"), (-1, "RF", "RR")):
      self.lib.init()
      out = self.follow([(x + (1.5 if -7.0 < x < -4.0 else -1.5 if 0.0 < x < 3.0 else 0.0), side * 3.0) for x in (-20.0 + 0.2 * i for i in range(200))], 4.0)
      for slot in (front, rear):
        d = [m[slot][0] for m in out if slot in m]
        d = [v for v in d if 1.0 < v < 15.0]
        speed = [abs(b - a) * 4 for a, b in zip(d, d[5:], strict=False)]  # m/s over 0.25 s
        self.assertGreater(min(speed), 2.0, slot)
        self.assertLess(max(speed), 6.5, slot)

  def test_side_starts_and_stops_softly(self):
    for slot, x, side in self.PLACES:
      self.lib.init()
      out = self.follow([(x, side * 3.5)] * 60 + [(x, side * (3.5 + min(i * 0.05, 2.0))) for i in range(120)])
      y = [m[slot][1] for m in out[60:]]
      steps = [b - a for a, b in zip(y, y[1:], strict=False)]
      self.assertGreaterEqual(min(steps), 0.0)  # no overshoot
      self.assertLess(max(abs(b - a) for a, b in zip(steps, steps[1:], strict=False)), 0.11)
      self.assertAlmostEqual(y[-1], 5.0, delta=0.45)


  def test_front_radar_alone(self):
    for place in (0, 1):
      for y, slot in ((3.4, "LF"), (-3.4, "RF")):
        self.lib.init()
        for i in range(40):
          self.front(0x21F, 30 + i * 0.05, y, 1.0, place=place)
          shown = self.step()
        self.assertEqual(set(shown), {slot})
        self.assertAlmostEqual(shown[slot][0], 32, delta=0.6)

  def test_front_radar_what_does_not_count(self):
    # parked, creeping, coming towards us, guessed, our own lane, too far to the side, empty
    for x, y, vx, state in ((30, 3.4, -20, 3), (30, 3.4, -17.5, 3), (50, 3.4, -45, 3), (30, 3.4, 0, 4), (30, 0.3, 0, 3), (30, 7.5, 0, 3), (0, 3.4, 0, 3)):
      self.lib.init()
      for _ in range(30):
        self.front(0x210, x, y, vx, state)
        self.assertEqual(self.step(), {})

  def test_front_radar_while_the_others_lose_it(self):
    """One car, one icon, and no gap or jump when the corner radars lose it and find it again"""
    for with_front in (False, True):
      self.lib.init()
      out = []
      for i in range(120):
        if i < 40 or i > 65:
          self.around(0x279, 30.2, 3.4, 0.1)
        if with_front:
          self.front(0x212, 30, 3.5, 0.0)
        out.append(self.step())
      out = out[20:]
      if with_front:
        self.assertTrue(all(set(o) == {"LF"} for o in out))
        self.assertLess(max(o["LF"][0] for o in out) - min(o["LF"][0] for o in out), 0.5)
      else:
        self.assertIn({}, out)


if __name__ == "__main__":
  unittest.main()
