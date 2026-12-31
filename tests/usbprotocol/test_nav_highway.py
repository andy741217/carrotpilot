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
BEGIN = {"Offset": (0, 13), "PathIndex": (13, 8), "SubPathIndex": (21, 6), "FuncRoadClass": (32, 3), "FormOfWay": (48, 4), "CyclicCounter": (56, 3)}
EMPTY = b"\xff" * 8
FULL = 64  # ticks for all messages once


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
void hear(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { nav_listen(&n, a, l, d, t); }
int press(uint32_t a, uint8_t l, uint8_t *d, uint32_t t) { return nav_press(&n, a, l, d, t); }
void op(uint32_t a, uint8_t l, const uint8_t *d, uint32_t t) { nav_openpilot(&n, a, l, d, t); }
int cruise(uint32_t a, uint8_t l, uint8_t *d, uint32_t t) { return nav_cruise(&n, a, l, d, t); }
uint32_t mirror(uint32_t a) { return nav_mirror(&n, a); }
void status(uint8_t *d) { nav_status(&n, d); }
"""
    with tempfile.TemporaryDirectory() as d:
      subprocess.run(["cc", "-shared", "-fPIC", "-fsanitize=undefined", "-fno-sanitize-recover", "-Wall", "-Wextra", "-Werror", "-I", BOARD, "-x", "c", "-",
                      "-o", f"{d}/nav.so"], input=src, text=True, check=True)
      cls.lib = ctypes.CDLL(f"{d}/nav.so")
    cls.lib.drive.argtypes = [ctypes.c_bool, ctypes.c_float, ctypes.c_uint32]
    cls.lib.hear.argtypes = [ctypes.c_uint32, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32]
    cls.lib.press.argtypes = [ctypes.c_uint32, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32]

    cls.lib.op.argtypes = cls.lib.hear.argtypes
    cls.lib.cruise.argtypes = cls.lib.press.argtypes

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
    for _ in range(3 * FULL):
      address, data = self.tick()
      seen.add(address)
      if data == EMPTY or not address:
        continue
      if address == 0x4B8:
        self.assertEqual({k: v for k, v in read(data, META).items() if k != "CyclicCounter"},
                         {"CountryCode": 276, "Major": 2, "Minor": 3, "DrivingSide": 1, "SpeedUnit": 0})
      elif address == 0x4BF:
        self.assertEqual((read(data, BEGIN)["SubPathIndex"], read(data, BEGIN)["FormOfWay"]), (position["PathIndex"], 1))
      elif address in (0x4B9, 0x4C1):
        segment = read(data, SEG)
        for name in ("PathIndex", "FuncRoadClass", "FormOfWay", "DirectionLanes", "SpeedLimit"):
          self.assertEqual(segment[name], position[name], name)
        self.assertEqual((segment["FuncRoadClass"], segment["FormOfWay"], segment["DividedRoad"]), (1, 1, 2))
      else:
        curve = read(data, CURVE)
        self.assertEqual((curve["PathIndex"], curve["Value0"], curve["Value1"], curve["ProfileType"]), (position["PathIndex"], 511, 511, 1))
    self.assertEqual(seen, {0, 0x4B8, 0x4B9, 0x4BA, 0x4BF, 0x4C1})

  def test_three_times_then_three_times_empty_and_counters_go_up_by_one(self):
    last, block = {}, []
    for _ in range(FULL * 12):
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
        count = read(data, {0x4B8: META, 0x4B9: SEG, 0x4BA: CURVE, 0x4C1: SEG, 0x4BF: BEGIN}[address])["CyclicCounter"]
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
    self.assertEqual([a for a, _ in out], [0x4B9] * 6 + [0x4C1] * 6 + [0] * 8)
    for i in (0, 6):
      self.assertEqual({d for _, d in out[i + 3:i + 6]}, {EMPTY})
      segment = read(out[i][1], SEG)
      self.assertEqual((segment["PathIndex"], segment["FuncRoadClass"], segment["FormOfWay"]), (0, 4, 3))
    self.assertEqual(self.tick()[0], 0x4B8)  # and from the start again

  def test_what_the_adas_unit_says(self):
    self.tick()
    hud = lambda hda: (hda << 30).to_bytes(16, "little")
    for hda in (0, 1, 2, 0, 2):
      self.lib.hear(0x1E0, 16, hud(hda), 0)
    self.lib.hear(0x1A0, 32, (1 << 68).to_bytes(32, "little"), 0)
    self.lib.hear(0x1EA, 32, (1 << 72 | 200 << 46 | 4 << 96 | 4 << 160 | 1 << 184 | 50 << 163).to_bytes(32, "little"), 0)  # 4 without a distance: nobody
    buf = ctypes.create_string_buffer(8)
    self.lib.status(buf)
    self.assertEqual(buf.raw[:6], bytes((ord("N"), 1, 2, 2, 1, 0b1001)))
    self.assertEqual(buf.raw[6:], bytes(2))

  # a frame of the EV6's camera, as recorded
  CAMERA = bytes.fromhex("000000" "02400008006400010000000000")

  def camera(self, seconds, answers_after=None, on=True, frame=CAMERA, hud=True, lfa=0, v=25.0):
    """The A-CAN with the camera's 0x50, and the DRV that switches LFA with every press, 0.14 s later. Returns (time in s, frame) of ours"""
    out, start, held, change = [], self.now, False, None
    for i in range(int(seconds * 100)):
      now = (start + i * 10_000) % 2**32
      self.lib.drive(on, v, now)
      if change is not None and i >= change:
        lfa, change = 2 - lfa, None
      if hud and i % 5 == 0:
        self.lib.hear(0x1E0, 16, (lfa << 47).to_bytes(16, "little"), now)
      sent = frame[:2] + bytes([i % 256]) + frame[3:]
      buf = ctypes.create_string_buffer(sent, 16)
      pressed = bool(self.lib.press(0x50, 16, buf, now))
      if pressed:
        out.append((i / 100, sent, buf.raw))
        if not held and answers_after is not None and len({int(t) for t, *_ in out}) >= answers_after:
          change = i + 14
      else:
        self.assertEqual(buf.raw, sent)
      held = pressed
    self.now = start + int(seconds * 1_000_000)
    return out

  def status(self):
    buf = ctypes.create_string_buffer(8)
    self.lib.status(buf)
    return {"on": buf.raw[1] & 1, "lfa": buf.raw[1] >> 1 & 3, "option": buf.raw[1] >> 3 & 7, "seen": buf.raw[1] >> 6 & 1, "acc": buf.raw[4] & 7,
            "presses": buf.raw[4] >> 4}

  def test_lfa_pressed_once_when_the_adas_unit_answers(self):
    out = self.camera(60, answers_after=1)
    self.assertEqual(len(out), 2)
    self.assertAlmostEqual(out[0][0], 2.0, delta=0.02)
    status = self.status()
    self.assertEqual((status["lfa"], status["seen"], status["presses"]), (2, 1, 1))
    self.assertEqual(self.camera(60, lfa=2), [])
    self.assertEqual(len(self.camera(60, lfa=0, answers_after=1)), 2)  # it went off on the way: once more

  def test_lfa_press_is_the_cameras_frame_but_for_the_button(self):
    for _, sent, ours in self.camera(3):
      self.assertEqual(ours[2], (sent[2] + 1) % 256)
      self.assertEqual(int.from_bytes(ours[3:], "little") ^ int.from_bytes(sent[3:], "little"), 1 << 56 - 24)

  def test_lfa_pressed_until_it_is_on(self):
    out = self.camera(600)
    starts = [t for t, *_ in out[::2]]
    self.assertEqual(len(out), 2 * len(starts))
    self.assertGreater(len(starts), 290)
    self.assertTrue(all(1.9 < b - a < 2.1 for a, b in zip(starts, starts[1:], strict=False)))
    self.assertEqual((self.status()["presses"], self.status()["acc"]), (15, 0))
    self.assertEqual(self.camera(5, on=False), [])
    self.assertEqual(len(self.camera(60, answers_after=1)), 2)  # it answers at last
    self.assertEqual(self.camera(60, lfa=2), [])  # not while it is on

  def test_no_lfa_press_is_wasted_in_p(self):
    self.assertEqual(self.camera(300, v=0.0), [])
    out = self.camera(20, v=8.0, answers_after=1)
    self.assertEqual(len(out), 2)
    self.assertEqual(self.status()["seen"], 1)

  def test_no_lfa_press(self):
    torque = int.from_bytes(self.CAMERA, "little")
    steers, asks, button = torque | 1 << 52, torque + (5 << 41), torque | 1 << 56
    for case in ({"on": False}, {"v": 0.0}, {"v": 5.5}, {"hud": False}, {"lfa": 1}, {"lfa": 2}, *({"frame": f.to_bytes(16, "little")} for f in (steers, asks, button))):
      with self.subTest(**case):
        self.lib.init()
        self.assertEqual(self.camera(20, **case), [])
    self.lib.init()
    self.lib.drive(True, 25.0, self.now % 2**32)
    for address, size in ((0x50, 32), (0x51, 16), (0x110, 32), (0x2A4, 24)):
      for t in range(0, 10_000_000, 10_000):
        self.lib.hear(0x1E0, 16, bytes(16), t)
        self.assertFalse(self.lib.press(address, size, bytes(size), t))

  def drive(self, seconds, hda=0, lfa=2, acc=1, v=25.0):
    """Returns what was sent, by address"""
    out = {}
    for _ in range(int(seconds * 8)):
      self.lib.hear(0x1E0, 16, (hda << 30 | lfa << 47).to_bytes(16, "little"), self.now % 2**32)
      self.lib.hear(0x1A0, 32, (acc << 68).to_bytes(32, "little"), self.now % 2**32)
      address, data = self.tick(v=v)
      out.setdefault(address, set()).add(data)
    return out

  # recorded in the EV6: nothing, the main button, SET, + and LFA
  REAL = [bytes.fromhex(x) for x in ("5c00082000000000", "8a30082000000000", "2bb0082000000000", "d270022000000000", "a160012000000000", "89c0802000000000")]

  @staticmethod
  def checksum(data):
    crc = 0
    for byte in data[1:]:
      crc ^= byte
      for _ in range(8):
        crc = (crc << 1 ^ (0x1D if crc & 0x80 else 0)) & 0xFF
    return crc ^ 0x97

  def buttons(self, seconds, acc, op=1, v=10.0, button=0, on=True, answers=True):
    """What the DRV gets in byte 2, 50 times a second. acc: its own cruise, which goes on at the end of a press as in the EV6"""
    out = []
    for i in range(round(seconds * 50)):
      t = self.now % 2**32
      self.lib.drive(on, v, t)
      for hear, mode in ((self.lib.op, op), (self.lib.hear, self.acc if acc is None else acc)):
        hear(0x1A0, 32, (mode << 68).to_bytes(32, "little"), t)
      frame = bytearray([0, i % 16 << 4, button, 0x20, 0, 0, 0, 0])
      frame[0] = self.checksum(frame)
      buf = ctypes.create_string_buffer(bytes(frame), 8)
      changed = bool(self.lib.cruise(0x1CF, 8, buf, t))
      self.assertEqual(buf.raw[0], self.checksum(buf.raw))
      self.assertEqual(buf.raw[1:2] + buf.raw[3:], bytes(frame[1:2] + frame[3:]))
      self.assertEqual(changed, buf.raw[2] != button)
      out.append(buf.raw[2])
      if acc is None and answers and changed and out[-3:] == [out[-1]] * 3:
        self.acc = {(0, 8): 1, (1, 8): 0, (4, 8): 0, (4, 2): 1}.get((self.acc, out[-1]), self.acc)
      self.now += 20_000
    return out

  def test_checksum_of_the_buttons(self):
    for data in self.REAL:
      self.assertEqual(data[0], self.checksum(data))

  def test_the_cruise_control_of_the_adas_unit_goes_on_by_one_press(self):
    for acc, button in ((0, 8), (4, 2)):
      self.lib.init()
      self.acc = acc
      self.assertEqual(set(self.buttons(3, None, op=0)), {0})  # openpilot is off
      self.assertEqual(set(self.buttons(0.9, None)), {0})
      self.assertIn(button, self.buttons(1, None))
      self.assertEqual(self.acc, 1)
      self.assertEqual(set(self.buttons(30, None)), {0})  # and stays on: main is a toggle

  def test_no_press_below_15_kph_and_then_it_comes(self):
    self.assertEqual(set(self.buttons(20, 0, v=3.0)), {0})
    self.assertEqual(self.buttons(1, 0, v=5.0).count(8), 6)  # as long as a tap of the driver

  def test_it_gives_up_until_openpilot_goes_on_again(self):
    self.assertEqual(self.buttons(60, 0).count(8), 3 * 6)
    self.assertEqual(set(self.buttons(1, 0, op=0)), {0})
    self.assertEqual(self.buttons(60, 0).count(8), 3 * 6)

  def test_a_frame_from_the_other_bus_in_between(self):
    """Its time is a bit later than ours, which is not an openpilot that is gone"""
    presses = 0
    for i in range(3000):
      t = self.now
      self.lib.drive(True, 10.0, t % 2**32)
      self.lib.op(0x1A0, 32, (1 << 68).to_bytes(32, "little"), (t + 300 * (i % 3 == 0)) % 2**32)
      self.lib.hear(0x1A0, 32, bytes(32), (t + 200) % 2**32)
      presses += bool(self.lib.cruise(0x1CF, 8, ctypes.create_string_buffer(8), t % 2**32))
      self.now += 20_000
    self.assertEqual(presses, 3 * 6)

  def test_no_press_without_openpilot_or_an_answer(self):
    for kwargs in ({"op": 0}, {"op": 4}, {"on": False}):
      self.lib.init()
      self.assertEqual(set(self.buttons(10, 0, **kwargs)), {0})
    for acc in (1, 2, 3):
      self.assertEqual(set(self.buttons(10, acc)), {0})
    self.lib.init()  # it says nothing
    for _ in range(500):
      self.lib.drive(True, 10.0, self.now % 2**32)
      self.lib.op(0x1A0, 32, (1 << 68).to_bytes(32, "little"), self.now % 2**32)
      self.assertFalse(self.lib.cruise(0x1CF, 8, ctypes.create_string_buffer(8), self.now % 2**32))
      self.now += 20_000

  def test_the_drivers_own_press_wins(self):
    self.buttons(1, 0)
    for button in (1, 2, 3, 4, 8, 0x20, 0x80):
      self.assertEqual(set(self.buttons(2, 0, button=button)), {button})
      self.assertEqual(set(self.buttons(0.9, 0)), {0})

  def test_only_the_buttons_are_changed(self):
    self.buttons(0.9, 0)
    for address in range(0x800):
      for size in (8, 16, 32):
        if (address, size) != (0x1CF, 8):
          self.assertFalse(self.lib.cruise(address, size, ctypes.create_string_buffer(size), self.now % 2**32))

  def test_the_map_that_worked(self):
    out = self.drive(20)
    self.assertEqual({(read(d, META)["CountryCode"], read(d, {"OptADAS": (40, 5)})["OptADAS"]) for d in out[0x4B8] if d != EMPTY}, {(276, 1)})
    self.assertTrue({0x4B9, 0x4BA, 0x4BF, 0x4C1} <= set(out))

  def test_what_the_adas_unit_would_do_is_repeated(self):
    for address, ours, every in ((0x12A, 0x18DAF1E7, 5), (0x1A0, 0x18DAF1E8, 5), (0x1E0, 0x18DAF1E9, 4), (0x1EA, 0x18DAF1EA, 1)):
      self.assertEqual([self.lib.mirror(address) for _ in range(2 * every)], ([0] * (every - 1) + [ours]) * 2)
    for address in (0x160, 0x200, 0x1DA, 0x345):
      self.assertFalse(any(self.lib.mirror(address) for _ in range(20)))

  def test_lfa_option_in_the_log(self):
    self.tick()
    self.lib.hear(0x1E0, 16, (2 << 27 | 1 << 47).to_bytes(16, "little"), 0)
    self.lib.hear(0x1A0, 32, (4 << 68).to_bytes(32, "little"), 0)
    self.assertEqual(self.status(), {"on": 1, "lfa": 1, "option": 2, "seen": 1, "acc": 4, "presses": 0})


if __name__ == "__main__":
  unittest.main()
