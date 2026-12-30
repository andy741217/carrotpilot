"""Offline fixtures only. No USB device is opened."""

import binascii
import csv
import gzip
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from . import ev6_read as ev


def sample(address, payload, size=32):
  # Synthetic values for an in-memory decoder fixture.
  d = bytearray(payload.to_bytes(size, "little"))
  crc = binascii.crc_hqx(d[2:] + address.to_bytes(2, "little"), 0) ^ {24: 0x819D, 32: 0x9F5B}[size]
  d[:2] = crc.to_bytes(2, "little")
  return bytes(d)


class TestESCCReader(unittest.TestCase):
  def test_existing_output_untouched(self):
    with TemporaryDirectory() as path:
      folder = Path(path)
      sentinel = folder / "summary.csv"
      sentinel.write_bytes(b"existing")
      with self.assertRaises(FileExistsError):
        ev.analyze([], folder)
      self.assertEqual(sentinel.read_bytes(), b"existing")
      self.assertEqual(list(folder.iterdir()), [sentinel])

  def test_direction_and_crc(self):
    good = sample(490, (1 << 160) | (25 << 139) | (29 << 152))
    hidden = sample(490, (4 << 160) | (44 << 139))
    bad = bytes([good[0] ^ 1]) + good[1:]
    rows = [(0.0, "can", 2, 490, hidden), (0.0, "sendcan", 0, 490, good), (0.05, "can", 2, 490, bad), (0.1, "can", 2, 490, good[:24])]
    with TemporaryDirectory() as path:
      folder = Path(path) / "run"
      stats = ev.analyze(rows, folder)
      rx = stats["can", 2, 490]
      self.assertEqual((rx["visible"], rx["bad_crc"], rx["other_length"]), (0, 1, 1))
      self.assertEqual(stats["sendcan", 0, 490]["LR"], 1)
      with gzip.open(folder / "display.csv.gz", "rt") as f:
        rx_row, tx_row = csv.DictReader(f)
      self.assertEqual((rx_row["LR_detect"], rx_row["LR_dist_m"]), ("4", ""))
      self.assertEqual((tx_row["LR_dist_m"], tx_row["LR_lat_m"]), ("2.5", "2.9"))
      self.assertEqual(len(list(ev.from_csv(folder / "frames.csv.gz"))), 3)

  def test_slot_boundaries(self):
    n = (2047 << 46) | (127 << 64) | (2 << 72) | (49 << 75) | (51 << 88) | (3 << 96) | (255 << 163) | (63 << 172) | (1 << 184)
    self.assertEqual(list(ev.display(sample(490, n))), [("LF", 2, 204.7, 12.7), ("RF", 3, 4.9, 5.1), ("LR", 0, 0.0, 0.0), ("RR", 1, 25.5, 6.3)])

  def test_object_signed_fields(self):
    data = sample(0x279, (5 << 24) | ((4096 - 13) << 64) | ((2048 - 17) << 76) | (61 << 87) | ((1024 - 4) << 98), 24)
    self.assertTrue(ev.check(0x279, data))
    self.assertFalse(ev.check(0x241, data))
    self.assertEqual(ev.obj(data), (5, -1.3, -1.7, 6.1, -0.4))

  def test_usb_fragments_and_echoes(self):
    d = sample(490, 0)

    def packet(flag):
      h = bytes([0xD5]) + ((490 << 3) | flag).to_bytes(4, "little")
      c = 0
      for b in h + d:
        c ^= b
      return h + bytes([c]) + d

    stream = packet(2) + packet(1) + packet(0)
    for i in range(len(stream)):
      one, tail = ev.unpack(stream[:i])
      two, tail = ev.unpack(tail + stream[i:])
      self.assertEqual((one + two, tail), ([(2, 490, d)], b""))
    with self.assertRaises(ValueError):
      ev.unpack(stream[:-1] + bytes([stream[-1] ^ 1]))

    class FakeInput:
      def controlRead(self, kind, req, v, i, n, timeout):
        assert kind == 0xC0 and v == i == 0
        return {0xC1: b"\x07", 0xDD: bytes.fromhex("faa039d8b960e483"), 0xD2: bytes(48)}[req]

      def bulkRead(self, ep, size, timeout):
        assert ep == 0x81
        return stream

    with patch.object(ev.time, "monotonic", side_effect=[0, 0, 0.25, 2.1, 2.2, 4.5]):
      result = list(ev.read_usb(FakeInput(), 2, TimeoutError))
    self.assertEqual([v[1:] for v in result], [("red_usb", 2, 490, d)])
    with patch.object(FakeInput, "controlRead", return_value=b"\x0a"), self.assertRaises(ValueError):
      list(ev.read_usb(FakeInput(), 2, TimeoutError))
