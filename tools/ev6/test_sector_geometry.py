import math
import struct
import unittest

from openpilot.system.manager.ev6_research.radar_interface import RadarInterface
from openpilot.system.manager.ev6_research.sector_geometry import project_sector
from tools.ev6.test_rear_track import cycle


class TestSectorGeometry(unittest.TestCase):
  def test_geometry(self):
    self.assertEqual(project_sector("L", 0, 305), (-9.75, 3.05))
    self.assertEqual(project_sector("R", 19, 305), (-.25, -3.05))
    for slot in range(20, 56):
      x, y = project_sector("L", slot, 465)
      self.assertAlmostEqual(math.hypot(x, y), 4.65)
      self.assertAlmostEqual(math.degrees(math.atan2(x, y)), (slot-19.5)*2.5)
      self.assertEqual((x, -y), project_sector("R", slot, 465))
    for args in [("L", -1, 1), ("R", 56, 1), ("?", 0, 300), ("L", 0, 8000), ("R", 17, 0)]:
      self.assertIsNone(project_sector(*args))

  def test_xy_matches_sample_and_preserves_median(self):
    import json
    radar = RadarInterface()
    for i in range(3):
      event = cycle(i, left=1, slot=18)
      frame = event.can[3]  # group 2 frame (sectors 14-20)
      data = bytearray(frame.dat)
      for offset in (20, 24):
        struct.pack_into("<H", data, offset, 250+10*i)
      frame.dat = bytes(data)
      payload = radar.update(event)
    row = json.loads(payload)["rear_tracks"]["L"]
    self.assertEqual((row["slot"], row["raw"], row["sample_raw"]), (18, 260, 270))
    self.assertEqual((row["scan_x_est_m"], row["scan_y_est_m"]), (-.75, 2.7))

