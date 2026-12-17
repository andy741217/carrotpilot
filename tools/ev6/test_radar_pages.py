import importlib.util
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

# Load the pure geometry and page logic without importing the Raylib package.
spec = importlib.util.spec_from_file_location("radar_pages", Path(__file__).resolve().parents[2] / "openpilot/selfdrive/ui/mici/onroad/radar_pages.py")
pages = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pages)


class TestRadarPages(unittest.TestCase):
  def test_reverse_hold_and_restore(self):
    p = pages.RadarPages()
    self.assertEqual(p.update("drive", 12, 0), 0)
    p.move(1)
    self.assertEqual(p.update("reverse", -1, 10), 2)
    p.move(1)
    self.assertEqual(p.update("drive", 1, 15), 2)
    self.assertEqual(p.update("drive", 1, 19.9), 2)
    self.assertEqual(p.update("drive", 1, 20), 1)

  def test_cancel(self):
    for gear, speed in (("park", 0), ("drive", 3), ("", 0), ("reverse", -3), ("drive", float("nan"))):
      p = pages.RadarPages()
      self.assertEqual(p.update("reverse", 0, 1), 2)
      self.assertEqual(p.update(gear, speed, 2), 0)
      self.assertEqual(p.update("drive", 0, 3), 0)

  def test_manual_zoom_only_at_low_speed(self):
    p = pages.RadarPages()
    p.update("drive", 0, 1)
    p.move(-1)
    self.assertEqual(p.update("drive", 0, 2), 2)
    self.assertEqual(p.update("drive", 12, 3), 1)
    p.move(1)
    self.assertEqual(p.update("drive", 12, 4), 0)

  def test_all_sources(self):
    pts = [Obj(trackId=i, radarSource=name, dRel=i, yRel=2) for name in ("frontRadar", "corner180", "corner235") for i in range(20)]
    pts[-1].yRel = float("nan")
    self.assertEqual(len(pages.radar_rows(Obj(points=pts[:30], displayPoints=pts[10:]))), 59)

  def test_lead(self):
    lead = Obj(present=True, radar=True, modelProb=0.9, dRel=21, yRel=0)
    self.assertEqual(pages.lead_source(lead), "FUSION")
    lead.radar = False
    self.assertEqual(pages.lead_source(lead), "VISION")
    lead.modelProb = 0.1
    self.assertIsNone(pages.lead_source(lead))
    lead.radar = True
    self.assertEqual(pages.lead_source(lead), "RADAR")

  def test_arcs(self):
    self.assertEqual(pages.arc_points(0, 15, 2.9, 1.9)[0][-1], (-5, -0.95))
    self.assertGreater(pages.arc_points(240, 15, 2.9, 1.9)[1][-1][1], 0.95)
    self.assertFalse(pages.arc_points(0, 0, 2.9, 1.9))


class TestSpasMonitor(unittest.TestCase):
  def test_rx_length_echo_and_expiration(self):
    monitor = pages.SpasMonitor()
    def observe(address, size, src=0, valid=True):
      frame = Obj(address=address, dat=bytes(size), src=src)
      monitor.observe(Obj(valid=valid, logMonoTime=100, can=[frame]))

    observe(0x165, 24, src=128)
    observe(0x165, 24, valid=False)
    observe(0x16A, 24)
    self.assertNotIn("RX", monitor.label(100))
    observe(0x165, 24)
    self.assertEqual(monitor.label(100).count("RX"), 1)
    observe(0x16A, 32, src=2)
    self.assertEqual(monitor.label(101).count("RX"), 2)
    self.assertNotIn("RX", monitor.label(1_000_000_100))
