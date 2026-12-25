"""The panda firmware's way of sending the turn signals of the EV6 (panda/board/drivers/hyundai_spas.h), with the real safety model."""
import ctypes
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

ROOT = Path(__file__).resolve().parents[2]
SPAS1, SPAS2 = 0x165, 0x16A
EV6 = 1 | 4 | 8 | 16 | 2048  # EV gas, long, camera SCC, LKA steering, direct cluster messages
KICK = 32768
HYUNDAI_CANFD = 28
HARNESS = r"""
#include "%s/panda/tests/libpanda/panda.c"
static CANPacket_t packet(uint32_t addr, uint8_t bus, uint8_t dlc, const uint8_t *data) {
  CANPacket_t p = {0};
  p.fd = 1U; p.addr = addr; p.bus = bus; p.data_len_code = dlc;
  memcpy(p.data, data, GET_LEN(&p));
  can_set_checksum(&p);
  return p;
}
void set_time(uint32_t us) { timer.CNT = us; }
int queued(void) { return (CAN_TX_BUFFER_SIZE - 1U) - can_slots_empty(&can_tx1_q); }
void host(uint32_t addr, uint8_t dlc, const uint8_t *data) { CANPacket_t p = packet(addr, 0U, dlc, data); can_send(&p, 0U, false); }
int stock(uint32_t addr, uint8_t bus, uint8_t dlc, const uint8_t *data, uint8_t *out) {
  CANPacket_t p = packet(addr, bus, dlc, data), o;
  bool sent = hyundai_spas_release(&p, &o);
  if (sent) { memcpy(out, o.data, GET_LEN(&o)); return can_check_checksum(&o) ? (int)o.addr : -1; }
  return 0;
}
void relay_fault(void) { safety_a.state.relay_malfunction = true; safety_b.state.relay_malfunction = true; }
uint32_t blocked(void) { return safety_tx_blocked; }
"""


def frame(address, counter=0, signal=0, **other):
  data = bytearray(24 if address == SPAS1 else 32)
  data[2] = counter
  if signal:
    data[16] = signal << 5
  for key, value in other.items():
    data[int(key[1:])] = value
  data[:2] = hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
  return bytes(data)


@unittest.skipUnless(shutil.which("gcc"), "needs gcc")
class TestSpasFirmware(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.folder = tempfile.TemporaryDirectory()
    source, cls.library = Path(cls.folder.name) / "test.c", Path(cls.folder.name) / "test.so"
    source.write_text(HARNESS % ROOT)
    include = [f"-I{ROOT / p}" for p in ("panda/tests/libpanda", "panda", "panda/board", "opendbc_repo")]
    subprocess.run(["gcc", "-shared", "-fPIC", "-std=gnu11", "-fno-builtin", "-w", *include, str(source), "-o", str(cls.library)], check=True)

  @classmethod
  def tearDownClass(cls):
    cls.folder.cleanup()

  def setUp(self):
    copy = Path(self.folder.name) / f"{self.id()}.so"  # fresh globals for every test
    shutil.copy(self.library, copy)
    self.lib = ctypes.CDLL(str(copy))
    self.assertEqual(self.lib.set_safety_hooks(HYUNDAI_CANFD, EV6 | KICK), 0)
    self.lib.set_time(1_000_000)

  def host(self, address, data):
    self.lib.host(address, 12 if len(data) == 24 else 13, data)

  def stock(self, address, data, bus=0):
    out = ctypes.create_string_buffer(64)
    sent = self.lib.stock(address, bus, 12 if len(data) == 24 else 13, data, out)
    return (sent, out.raw[:len(data)]) if sent else None

  def test_only_behind_the_stock_frame(self):
    self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 7)))
    for signal in (3, 4):
      self.host(SPAS2, frame(SPAS2, 99, signal))
      self.assertEqual((self.lib.queued(), self.lib.blocked()), (0, 0))  # held, neither sent nor refused
      self.assertIsNone(self.stock(SPAS1, frame(SPAS1, 7)))
      address, data = self.stock(SPAS2, frame(SPAS2, 7))
      self.assertEqual((address, data), (SPAS2, frame(SPAS2, 8, signal)))  # goes on with the stock counter
      self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 8)))  # once
    self.host(SPAS1, frame(SPAS1, 5))
    self.assertEqual(self.stock(SPAS1, frame(SPAS1, 9)), (SPAS1, frame(SPAS1, 5)))

  def test_the_counter_wraps(self):
    self.host(SPAS2, frame(SPAS2, 1, 3))
    self.assertEqual(self.stock(SPAS2, frame(SPAS2, 255))[1], frame(SPAS2, 0, 3))

  def test_the_newest_frame_counts_and_an_old_one_is_dropped(self):
    self.host(SPAS2, frame(SPAS2, 0, 3))
    self.host(SPAS2, frame(SPAS2, 0, 4))
    self.assertEqual(self.stock(SPAS2, frame(SPAS2, 1))[1], frame(SPAS2, 2, 4))
    self.host(SPAS2, frame(SPAS2, 0, 3))
    self.lib.set_time(1_050_000)
    self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 3)))

  def test_nothing_but_the_turn_signal(self):
    for bad in ({"b3": 1}, {"b31": 1}, {"b16": 0x61}, {"b16": 0x20}, {"b16": 0xA0}, {"b16": 0xE0}, {"b17": 0x60}):
      self.host(SPAS2, frame(SPAS2, 0, 3))
      self.host(SPAS2, frame(SPAS2, 0, **bad))
      self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 1)), bad)  # and the good one before it is gone too
      self.assertEqual(self.lib.queued(), 0)
    self.host(SPAS1, frame(SPAS1, 0, b16=0x60))
    self.assertIsNone(self.stock(SPAS1, frame(SPAS1, 1)))

  def test_damaged_stock_frame_other_bus_and_relay_fault(self):
    damaged = bytearray(frame(SPAS2, 1))
    damaged[20] ^= 1
    for data, bus in ((bytes(damaged), 0), (frame(SPAS2, 1), 1), (frame(SPAS2, 1), 2)):
      self.host(SPAS2, frame(SPAS2, 0, 3))
      self.assertIsNone(self.stock(SPAS2, data, bus))
    self.host(SPAS2, frame(SPAS2, 0, 3))
    self.lib.relay_fault()
    self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 1)))

  def test_not_without_the_flag(self):
    for mode, param in ((HYUNDAI_CANFD, EV6), (0, 0)):
      self.lib.set_safety_hooks(mode, param)
      before = self.lib.blocked()
      self.host(SPAS2, frame(SPAS2, 0, 3))
      self.assertEqual(self.lib.blocked(), before + 1)
      self.assertIsNone(self.stock(SPAS2, frame(SPAS2, 1)))

  def test_other_messages_go_out_as_before(self):
    self.host(0x1A0, bytes(32))  # refused or sent, but never held
    self.assertIsNone(self.stock(0x1A0, bytes(32)))
    self.lib.host(0x1EA, 13, bytes(32))
    self.assertEqual(self.lib.queued(), 1)


if __name__ == "__main__":
  unittest.main()
