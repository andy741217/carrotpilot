#!/usr/bin/env python3
import ctypes
import subprocess
import tempfile
import unittest
from pathlib import Path

BOARD = Path(__file__).parents[2] / "board"
# name: (start, size), little endian, as in _hyundai_reversed_ccnc_canfd.dbc of sunnypilot/opendbc f02abfaa
INFO = {"LinkClass": (0, 3), "SpdUnit": (6, 2), "SpdLimit": (8, 8), "CountryCode": (16, 11), "MapSource": (27, 3)}
POS = {"Offset": (0, 13), "PathIndex": (13, 5), "CyclicCounter": (18, 3), "FuncRoadClass": (43, 3), "FormOfWay": (46, 4), "DirectionLanes": (50, 4),
       "SpeedLimit": (54, 5)}
META = {"CountryCode": (3, 10), "Major": (30, 2), "Minor": (32, 4), "DrivingSide": (36, 2), "SpeedUnit": (38, 2), "CyclicCounter": (45, 3)}
SEG = {"Offset": (0, 13), "PathIndex": (13, 9), "CalculatedRoute": (22, 2), "FuncRoadClass": (24, 3), "SpeedLimit": (27, 5), "FormOfWay": (32, 4),
       "DirectionLanes": (36, 4), "SpeedLimitUnder5": (40, 3), "DividedRoad": (43, 2), "CyclicCounter": (45, 3), "Retransmission": (48, 8)}
CURVE = {"Offset": (0, 13), "PathIndex": (13, 10), "Distance": (23, 10), "Value0": (33, 10), "Value1": (43, 10), "ProfileType": (53, 5),
         "CyclicCounter": (58, 3)}
EMPTY = b"\xff" * 8


def read(data, fields):
  raw = int.from_bytes(data, "little")
  return {name: raw >> start & (1 << size) - 1 for name, (start, size) in fields.items()}


class TestNavHighway(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    src = """#include "nav_highway.h"
static nav_state_t n;
void init(void) { nav_init(&n); }
void drive(bool on, float v, uint32_t t) { nav_drive(&n, on, v, t); }
int change(uint32_t a, uint8_t l, uint8_t *d) { return nav_change(&n, a, l, d); }
uint32_t next(uint8_t *d) { return nav_next(&n, d); }
void hear(uint32_t a, uint8_t l, const uint8_t *d) { nav_listen(&n, a, l, d); }
int show(uint8_t *d) { return nav_show(&n, d); }
void status(uint8_t *d) { nav_status(&n, d); }
"""
    with tempfile.TemporaryDirectory() as d:
      subprocess.run(["cc", "-shared", "-fPIC", "-fsanitize=undefined", "-fno-sanitize-recover", "-Wall", "-Wextra", "-Werror", "-I", BOARD, "-x", "c", "-",
                      "-o", f"{d}/nav.so"], input=src, text=True, check=True)
      cls.lib = ctypes.CDLL(f"{d}/nav.so")
    cls.lib.drive.argtypes = [ctypes.c_bool, ctypes.c_float, ctypes.c_uint32]

  def setUp(self):
    self.lib.init()
    self.now = 2**32 - 2_000_000  # the timer wraps on the way

  def tick(self, on=True, v=25.0):
    self.lib.drive(on, v, self.now % 2**32)
    self.now += 125_000
    buf = ctypes.create_string_buffer(8)
    return self.lib.next(buf), buf.raw

  def change(self, address, data=bytes(8)):
    buf = ctypes.create_string_buffer(data, len(data))
    return bool(self.lib.change(address, len(data), buf)), buf.raw

  def test_nothing_without_openpilot(self):
    for _ in range(100):
      self.assertEqual(self.tick(on=False)[0], 0)
      for address in (0x4A3, 0x4B4, 0x160, 0x4A0):
        self.assertEqual(self.change(address, bytes(range(8))), (False, bytes(range(8))))

  def test_only_two_messages_are_changed(self):
    self.tick()
    for address in range(0x800):
      self.assertEqual(self.change(address, bytes(8))[0], address in (0x4A3, 0x4B4), hex(address))
      self.assertFalse(self.change(address, bytes(16))[0])

  def test_all_say_the_same(self):
    self.tick()
    info, position = read(self.change(0x4A3)[1], INFO), read(self.change(0x4B4)[1], POS)
    self.assertEqual(info, {"LinkClass": 1, "SpdUnit": 1, "SpdLimit": 100, "CountryCode": 276, "MapSource": 1})
    seen = set()
    for _ in range(200):
      address, data = self.tick()
      seen.add(address)
      if data == EMPTY or not address:
        continue
      if address == 0x4B8:
        self.assertEqual({k: v for k, v in read(data, META).items() if k != "CyclicCounter"},
                         {"CountryCode": 276, "Major": 2, "Minor": 3, "DrivingSide": 1, "SpeedUnit": 0})
      elif address == 0x4B9:
        segment = read(data, SEG)
        for name in ("PathIndex", "FuncRoadClass", "FormOfWay", "DirectionLanes", "SpeedLimit"):
          self.assertEqual(segment[name], position[name], name)
        self.assertEqual((segment["FuncRoadClass"], segment["FormOfWay"], segment["DividedRoad"]), (1, 1, 2))
      else:
        curve = read(data, CURVE)
        self.assertEqual((curve["PathIndex"], curve["Value0"], curve["Value1"], curve["ProfileType"]), (position["PathIndex"], 511, 511, 1))
    self.assertEqual(seen, {0, 0x4B8, 0x4B9, 0x4BA})

  def test_three_times_then_three_times_empty_and_counters_go_up_by_one(self):
    last, block = {}, []
    for _ in range(40 * 12):
      address, data = self.tick()
      if not address:
        self.assertEqual(block, [])
        continue
      block.append((address, data))
      if len(block) == 6:
        self.assertEqual(len({a for a, _ in block}), 1)
        self.assertEqual(len({d for _, d in block[:3]}), 1)
        self.assertNotEqual(block[0][1], EMPTY)
        self.assertEqual({d for _, d in block[3:]}, {EMPTY})
        address, data = block[0]
        count = read(data, {0x4B8: META, 0x4B9: SEG, 0x4BA: CURVE}[address])["CyclicCounter"]
        if address in last:
          self.assertEqual(count, (last[address] + 1) % 8)
        last[address], block = count, []
    counts = [read(self.change(0x4B4)[1], POS)["CyclicCounter"] for _ in range(20)]
    self.assertEqual(counts, [i % 8 for i in range(20)])

  def test_the_place_moves_with_the_car(self):
    self.tick()
    for v in (0.0, 10.0, 30.0):
      before = read(self.change(0x4B4)[1], POS)["Offset"]
      for _ in range(80):  # 10 s
        self.tick(v=v)
      self.assertAlmostEqual(read(self.change(0x4B4)[1], POS)["Offset"] - before, 10 * v, delta=2)
    places, segments = [], []
    for _ in range(8 * 600):  # 18 km: twice round
      address, data = self.tick(v=30.0)
      place = read(self.change(0x4B4)[1], POS)["Offset"]
      places.append(place)
      self.assertLess(place, 8191)
      if address == 0x4B9 and data != EMPTY:
        segments.append((read(data, SEG)["Offset"] - place) % 8191)
    self.assertGreaterEqual(sum(b < a for a, b in zip(places, places[1:], strict=False)), 2)
    behind = [s - 8191 if s > 4000 else s for s in segments]
    self.assertTrue(all(-1050 < b <= 2000 for b in behind), (min(behind), max(behind)))

  def test_taken_back_at_once_when_openpilot_is_gone(self):
    for _ in range(50):
      self.tick()
    out = [self.tick(on=False) for _ in range(20)]
    self.assertFalse(self.change(0x4A3)[0])
    self.assertEqual([a for a, _ in out], [0x4B9] * 6 + [0] * 14)
    self.assertEqual({d for _, d in out[3:6]}, {EMPTY})
    segment = read(out[0][1], SEG)
    self.assertEqual((segment["PathIndex"], segment["FuncRoadClass"], segment["FormOfWay"]), (0, 4, 3))
    self.assertEqual(self.tick()[0], 0x4B8)  # and from the start again

  def test_what_the_adas_unit_says(self):
    self.tick()
    hud = lambda hda: (hda << 30).to_bytes(16, "little")
    for hda in (0, 1, 2, 0, 2):
      self.lib.hear(0x1E0, 16, hud(hda))
    self.lib.hear(0x1A0, 32, (1 << 68).to_bytes(32, "little"))
    self.lib.hear(0x1EA, 32, (1 << 72 | 1 << 184).to_bytes(32, "little"))
    buf = ctypes.create_string_buffer(8)
    self.lib.status(buf)
    self.assertEqual(buf.raw[:6], bytes((ord("N"), 1, 2, 2, 1, 0b1001)))
    scene = ctypes.create_string_buffer(32)
    self.assertTrue(self.lib.show(scene))
    self.assertEqual(int.from_bytes(scene.raw, "little"), 2 << 32)
    self.lib.hear(0x1E0, 16, hud(0))
    self.assertFalse(self.lib.show(ctypes.create_string_buffer(32)))


if __name__ == "__main__":
  unittest.main()
