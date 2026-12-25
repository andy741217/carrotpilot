import unittest
from types import SimpleNamespace

from tools.ev6.nav_check import Stats


class TestNavReport(unittest.TestCase):
  def test_icon_and_rejected_frames(self):
    stats = Stats()
    frames = [SimpleNamespace(address=0x1E0, dat=(1 << bit).to_bytes(16, "little"), src=src)
              for bit, src in [(30, 2), (31, 2), (31, 194)]]
    stats.add_file([SimpleNamespace(which=lambda: "can", logMonoTime=1, can=frames)])
    self.assertIn("50.0%", stats.report()[0])
    self.assertEqual(stats.buses[194], 1)
    self.assertNotIn((0x1E0, 194), stats.count)

  def test_ambiguous_status_without_distance(self):
    stats = Stats()
    data = (4 << 72 | 4 << 96 | 1 << 75).to_bytes(32, "little")
    frames = [SimpleNamespace(address=0x1EA, dat=data, src=src) for src in (2, 128, 192)]
    stats.add_file([SimpleNamespace(which=lambda: "can", logMonoTime=1, can=frames)])
    self.assertEqual(stats.cars[2]["左前"], 0)
    self.assertEqual(stats.cars[2]["右前"], 1)
    self.assertEqual(set(stats.cars), {2, 128})
