import unittest

from openpilot.system.manager.ev6_research.left_zone import LeftZone
from openpilot.system.manager.ev6_research.radar_interface import RadarInterface
from openpilot.system.manager.ev6_research.rear_track import MS, TTL
from tools.ev6.test_radar_pages import pages
from tools.ev6.test_rear_track import cycle


class TestLeftZone(unittest.TestCase):
  def setUp(self):
    self.zone = LeftZone()

  def feed(self, ms, slot, state="bcw", start=0):
    row = dict(t=ms*MS, state=state, slot=slot, sample_raw=300, start=start)
    self.zone.observe(row)
    return self.zone.snapshot(ms*MS, row)

  def test_crossing_needs_a_continuous_quarter_second(self):
    self.assertEqual(self.feed(0, 17)["stable"], "rear")
    for ms in (50, 100, 150, 200, 250, 299):
      self.assertEqual(self.feed(ms, 23, "follow")["stable"], "rear")
    self.assertEqual(self.feed(300, 23)["stable"], "front")
    for ms in range(350, 601, 50):
      last = self.feed(ms, 19)
    self.assertEqual(last["stable"], "rear")

  def test_acquisition_counts_real_samples_not_elapsed_wall_time(self):
    for ms in (0, 50, 100, 150, 150, 179):
      self.assertFalse(self.feed(ms, 18)["ready"])
    row = dict(t=179*MS, start=0, state="bcw")
    self.assertFalse(self.zone.snapshot(270*MS, row)["ready"])
    self.assertTrue(self.feed(200, 18, "follow")["ready"])
    self.assertFalse(self.feed(450, 18)["ready"])

  def test_window_edges_and_reset(self):
    for ms in (0, 60, 120):
      self.assertFalse(self.feed(ms, 18)["ready"])
    self.assertTrue(self.feed(180, 18)["ready"])
    self.assertIsNone(self.feed(200, 18, "dot"))
    for ms in (250, 350, 400):
      self.assertFalse(self.feed(ms, 18)["ready"])
    self.assertTrue(self.feed(500, 18)["ready"])
    for ms in (550, 650, 700, 801):
      self.assertFalse(self.feed(ms, 18, start=550*MS)["ready"])
    self.assertTrue(self.feed(850, 18, start=550*MS)["ready"])
    self.assertFalse(self.feed(800, 18, start=550*MS)["ready"])

  def test_short_candidate_stays_a_dot_and_expires(self):
    radar, ui = RadarInterface(), pages.SpasMonitor()
    for i in range(10):
      event = cycle(i, left=1, slot=17, flag=2 if i < 6 else 1)
      ui.observe_xy(radar.update(event))
      if i >= 2:
        self.assertEqual(ui.rear_markers(event.logMonoTime)[0], (pages.SectorCue(2.5, "dot"),))
    self.assertEqual(ui.rear_markers(500*MS), ((), ()))

  def test_neutral_reversal_drop_and_expiry(self):
    self.assertIsNone(self.feed(0, 20)["stable"])
    self.feed(50, 19)
    self.feed(100, 23)
    self.assertIsNone(self.feed(150, 20)["pending_ms"])
    self.feed(200, 23)
    self.assertIsNone(self.feed(250, 19)["pending_ms"])
    self.feed(300, 23)
    self.assertEqual(self.feed(400, 23)["pending_ms"], 0)
    self.assertEqual(self.feed(400, 19)["observed"], "front")
    row = dict(t=400*MS, state="follow", start=0)
    self.assertEqual(self.zone.snapshot(row["t"]+TTL-1, row)["stable"], "rear")
    self.assertIsNone(self.zone.snapshot(row["t"]+TTL, row))
    self.assertEqual(self.feed(650, 23)["stable"], "front")

  def test_run_changes_and_loss_of_bcw(self):
    self.feed(100, 17)
    self.assertIsNone(self.feed(150, 23, "dot"))
    self.assertEqual(self.feed(200, 23)["stable"], "front")
    self.assertEqual(self.feed(250, 17, start=50*MS)["stable"], "rear")
    self.assertEqual(self.feed(100, 23, start=50*MS)["stable"], "front")
    self.assertIsNone(self.feed(150, 56))

  def test_marker_positions_and_old_records(self):
    row = dict(t=10, raw=300, state="bcw", bcw_t=10)
    self.assertIsNone(pages.sector_cue(row, 10)[0].zone)
    row["scan_zone"] = dict(t=9, stable="front")
    self.assertIsNone(pages.sector_cue(row, 10)[0].zone)
    row["scan_zone"]["t"] = 10
    cue = pages.sector_cue(row, 10)[0]
    for w, h in ((185, 215), (310, 380)):
      view = pages.BevMap(w, h)
      for sign in (1, -1):
        x, y, dy = cue.layout(view.cx, view.cy, w, sign)
        self.assertEqual(y < view.cy, sign == 1)
        self.assertTrue(17 < x < w-17 and 25 < y+dy < h-25)
    row["state"] = "dot"
    self.assertIsNone(pages.sector_cue(row, 10)[0].zone)

