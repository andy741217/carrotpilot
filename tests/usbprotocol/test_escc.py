#!/usr/bin/env python3
import ctypes
import subprocess
import tempfile
import unittest
from pathlib import Path

from panda.tests.libpanda import libpanda_py

BOARD = Path(__file__).parents[2] / "board"
CAR, DRV, BLOCK = 0, 2, -1
OURS = {0x12A: 60, 0x1A0: 100, 0x1E0: 250, 0x1EA: 250, 0x200: 250}  # ms until the ADAS unit may take over
SIZES = {0x12A: 16, 0x1A0: 32, 0x1E0: 16, 0x1EA: 32, 0x200: 8, 0x160: 16, 0x1DA: 32, 0x345: 8}
ACTIVE = {0x12A: 52, 0x1A0: 68}  # a bit that says that the ADAS unit steers or holds the speed


class BusConfig(ctypes.Structure):
  _fields_ = [("bus_lookup", ctypes.c_uint8), ("can_num_lookup", ctypes.c_uint8), ("can_speed", ctypes.c_uint32), ("can_data_speed", ctypes.c_uint32),
              ("canfd_auto", ctypes.c_bool), ("canfd_enabled", ctypes.c_bool), ("brs_enabled", ctypes.c_bool), ("canfd_non_iso", ctypes.c_bool)]


class TestBusNumbers(unittest.TestCase):
  """At the camera of an EV6 the main wire pair of the harness is the A-CAN. It gets number 1, the E-CAN gets 0."""
  def tearDown(self):
    libpanda_py.libpanda.can_set_swapped(False)
    libpanda_py.libpanda.can_set_orientation(False)

  def test_numbers(self):
    lpp = libpanda_py.libpanda
    config = (BusConfig * 3).in_dll(lpp, "bus_config")
    # {can core: bus} for both ways to plug in the harness
    for flipped, swapped, expected in ((False, False, [0, 1, 2]), (True, False, [2, 1, 0]), (False, True, [1, 0, 2]), (True, True, [2, 0, 1])):
      for swap_first in (False, True):
        with self.subTest(flipped=flipped, swapped=swapped):
          steps = [(lpp.can_set_orientation, flipped), (lpp.can_set_swapped, swapped)]
          for f, value in reversed(steps) if swap_first else steps:
            f(value)
          self.assertEqual([c.bus_lookup for c in config], expected)
          for can_num, bus in enumerate(expected):
            self.assertEqual(config[bus].can_num_lookup, can_num)


class TestESCC(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    with tempfile.TemporaryDirectory() as d:
      src = """#include <stdint.h>
#include <stdbool.h>
#include "escc_canfd_core.h"
static escc_state_t st;
int asked(int bus, bool extended, uint32_t addr, uint8_t len, const uint8_t *data) { return escc_asked(bus, extended, addr, len, data); }
void answer(uint8_t *data) { escc_answer(data); }
int steering(uint8_t *data) { return escc_steering_for_drv(&st, 0xEA, 24, data); }
void init(void) { escc_init(&st); }
void tick(uint32_t t) { escc_tick(&st, t); }
int route(int bus, uint32_t addr, uint8_t len, const uint8_t *data, uint32_t t) { return escc_route(&st, bus, addr, len, data, t); }
"""
      subprocess.run(["cc", "-shared", "-fPIC", "-I", BOARD, "-x", "c", "-", "-o", f"{d}/escc.so"], input=src, text=True, check=True)
      cls.lib = ctypes.CDLL(f"{d}/escc.so")
    cls.lib.route.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32]

  def setUp(self):
    self.lib.init()

  def route(self, bus, addr, ms, active=False, start=0):
    data = bytearray(SIZES.get(addr, 8))
    if active:
      data[ACTIVE[addr] // 8] |= 1 << (ACTIVE[addr] % 8)
    return self.lib.route(bus, addr, len(data), bytes(data), (start + ms * 1000) % 2**32)

  def test_factory_car(self):
    for addr in SIZES:
      self.assertEqual(self.route(DRV, addr, 0), CAR)
    for addr in (0x35, 0x175, 0x1CF, 0xEA):
      self.assertEqual(self.route(CAR, addr, 0), DRV)

  def test_openpilot_replaces_five_messages(self):
    for addr in OURS:
      self.assertEqual(self.route(CAR, addr, 0), BLOCK)
      self.assertEqual(self.route(DRV, addr, 1), BLOCK)
    for addr in (0x160, 0x1DA, 0x345):  # AEB
      self.assertEqual(self.route(DRV, addr, 1), CAR)

  def test_answers_only_the_question(self):
    question = b"KSDV1?\x00\x00"
    self.assertTrue(self.lib.asked(CAR, True, 0x18DAE5F1, 8, question))
    for args in ((DRV, True, 0x18DAE5F1, 8, question), (1, True, 0x18DAE5F1, 8, question), (CAR, False, 0x18DAE5F1, 8, question),
                 (CAR, True, 0x18DAE5F2, 8, question), (CAR, True, 0x18DAE5F1, 7, question), (CAR, True, 0x18DAE5F1, 8, b"KSDV1!\x00\x00"),
                 (CAR, True, 0x18DAE5F1, 8, bytes(8)), (CAR, True, 0x18DAF1E5, 8, question)):
      self.assertFalse(self.lib.asked(*args), args)
    data = ctypes.create_string_buffer(8)
    self.lib.answer(data)
    self.assertEqual(data.raw, b"KSDV1!\x01\x00")

  def test_adas_unit_sees_its_own_steering_only(self):
    def shown(real, other=0):
      data = ctypes.create_string_buffer(bytes([other] * 6 + [(other & 0xFE) | real] + [other] * 17), 24)
      changed = self.lib.steering(data)
      self.assertEqual(changed, data.raw != bytes([other] * 6 + [(other & 0xFE) | real] + [other] * 17))
      self.assertEqual(data.raw[:6] + data.raw[7:], bytes([other] * 23))  # torque, angle and fault bits stay
      self.assertEqual(data.raw[6] & 0xFE, other & 0xFE)
      return data.raw[6] & 1

    self.assertEqual((shown(0), shown(1)), (0, 1))  # no openpilot: as it is
    self.route(DRV, 0x12A, 0)
    self.route(CAR, 0x12A, 1, active=True)
    for other in (0, 0xFF, 0x5A):
      self.assertEqual((shown(0, other), shown(1, other)), (0, 0))
    self.assertEqual(self.route(DRV, 0x12A, 10, active=True), BLOCK)  # it steers itself, held back
    self.assertEqual((shown(0), shown(1)), (1, 1))
    self.route(DRV, 0x12A, 20)
    self.assertEqual(shown(1), 0)
    self.lib.tick(100_000)  # openpilot is gone
    self.assertEqual((shown(0), shown(1)), (0, 1))

  def test_back_when_openpilot_stops(self):
    for start in (0, 2**32 - 20000):
      for addr, timeout in OURS.items():
        with self.subTest(addr=hex(addr), start=start):
          self.lib.init()
          self.route(CAR, addr, 0, start=start)
          self.assertEqual(self.route(DRV, addr, timeout - 5, start=start), BLOCK)
          self.assertEqual(self.route(DRV, addr, timeout + 5, start=start), CAR)

  def test_never_back_while_the_adas_unit_wants_to_drive(self):
    for addr in ACTIVE:
      self.lib.init()
      self.route(CAR, addr, 0)
      for ms in range(10, 5000, 10):
        self.assertEqual(self.route(DRV, addr, ms, active=True), BLOCK)
      self.assertEqual(self.route(DRV, addr, 5000), CAR)
      self.assertEqual(self.route(DRV, addr, 5010, active=True), CAR)  # the driver switched it on again


if __name__ == "__main__":
  unittest.main()
