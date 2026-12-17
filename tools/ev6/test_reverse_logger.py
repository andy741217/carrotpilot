import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import patch

from openpilot.system.manager import reverse_logger as mod

S = 10**9


class TestReverseLogger(unittest.TestCase):
  def setUp(self):
    directory = tempfile.TemporaryDirectory()
    self.addCleanup(directory.cleanup)
    self.root = Path(directory.name)
    self.log = mod.ReverseLogger(self.root, lambda packet: packet)
    self.addCleanup(self.log.close)
    self.event = Obj(valid=True, can=[Obj(address=0x165, src=0, dat=bytes(24)), Obj(address=0x16A, src=1, dat=b"\x00\xff"),
                                     Obj(address=123, src=128, dat=b"echo")])

  def send(self, second, gear):
    self.log.state(second * S, gear, 1.23)
    self.log.packet(second * S, self.event)

  def rows(self):
    self.log.close()
    result = []
    for path in self.root.glob("*.csv"):
      with path.open() as f:
        result.append(list(csv.DictReader(f)))
    return result

  def test_window(self):
    for i in range(15):
      self.send(i, "reverse" if 6 <= i < 8 else "drive")
    self.assertFalse(self.log.active)
    rows, = self.rows()
    self.assertEqual(len(rows), 26)
    self.assertEqual(rows[0]["relative_ms"], "-5000.000")
    self.assertEqual(rows[-1]["relative_ms"], "7000.000")
    self.assertEqual(rows[10]["gear"], "reverse")
    self.assertEqual(rows[11]["data_hex"], "00ff")
    self.assertEqual({r["can_id"] for r in rows}, {"0x165", "0x16A"})

  def test_quick_return_and_shutdown(self):
    for i, gear in enumerate(("drive", "reverse", "drive", "reverse", "reverse")):
      self.send(i, gear)
    self.assertEqual(sorted(len(rows) for rows in self.rows()), [10, 10])

  def test_no_reverse_and_missing_state(self):
    self.send(1, "drive")
    self.assertFalse(self.rows())
    self.send(2, "reverse")
    self.log.tick(8 * S)
    self.assertFalse(self.log.active)

  def test_space(self):
    with patch.object(mod, "RESERVE", 10**20), self.assertRaises(OSError):
      self.send(1, "reverse")
    self.assertFalse(self.rows())

  def test_rotation(self):
    self.send(1, "reverse")
    self.send(2, "park")
    self.log.close()
    unrelated = self.root / "other.csv"
    unrelated.touch()
    with patch.object(mod, "LIMIT", 100):
      self.log.check_space()
    self.assertEqual(list(self.root.iterdir()), [unrelated])
