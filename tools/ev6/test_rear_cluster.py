import json
import unittest
from types import SimpleNamespace as Obj

from openpilot.system.manager.ev6_research.radar_interface import RadarInterface, RearClusterFilter, TAG, read_display
from openpilot.system.manager.ev6_research.rear_track import MS, TTL
from tools.ev6.test_radar_pages import pages
from tools.ev6.test_rear_track import cycle


def track(state="bcw", x=-3.0, y=3.6, *, ms=300, start=0, side="L", ready=True, stable="rear"):
  row = dict(state=state, scan_x_est_m=x, scan_y_est_m=y, t=ms*MS, start=start*MS)
  row["scan_zone" if side == "L" else "cluster_zone"] = dict(t=row["t"], ready=ready, stable=stable)
  return row


def payload(left=None, right=None):
  return json.dumps(dict(schema=TAG, rows=[], bcw_sides={"L": True, "R": True},
                         rear_tracks={"L": left, "R": right})).encode()


class TestRearClusterPoints(unittest.TestCase):
  def setUp(self):
    self.filter = RearClusterFilter()
    self.radar = Obj(points=[], errors=Obj(canError=False))

  def feed(self, left=None, right=None, *, ms=300):
    self.filter.observe(payload(left, right), ms*MS)
    return self.filter.snapshot(self.radar, ms*MS, ms/1000)[1]

  def test_both_sides_calibration_and_limits_unchanged(self):
    points = self.feed(track(), track("follow", -5.0, -3.6, side="R"))
    self.assertEqual([(p.trackId, p.radarSource, p.dRel, p.yRel, p.measured) for p in points],
                     [(2000, "rearScan", -3.5, 4.1, True), (2001, "rearScan", -5.5, -4.1, True)])
    points = self.feed(track(x=-25.5, y=6.3), track(x=-1.25, y=-6.5, side="R"))
    self.assertEqual([(p.dRel, p.yRel) for p in points], [(-25.5, 6.3), (-1.75, -6.3)])
    p = self.feed(track(x=15.0, y=9.0, stable="front"))[0]
    self.assertEqual((p.dRel, p.yRel), (15.0, 6.3))

  def test_no_nominal_position_even_with_bcw_still_active(self):
    self.assertFalse(self.feed())
    self.assertFalse(self.feed(track("dot")))
    self.assertFalse(self.feed(track(ready=False)))
    self.assertTrue(self.feed(track(x=7.4, stable="front")))
    self.assertFalse(self.feed(ms=350))
    self.assertFalse(self.feed(track(ms=400, ready=False), ms=400))

  def test_geometry_and_metadata_gates(self):
    for row in (track(x=15.1), track(x=-25.6), track(y=1.3), track(y=9.1), track(y=-3.6),
                track(x=float("nan")), track(y=float("inf")), track(x="-3.0"), track(x=True),
                track(ms=301), track(start=180), track(stable=None), track(stable="front"),
                dict(track(), scan_zone={}), dict(track(), scan_zone=dict(ready=True, t=0, stable="rear")),
                dict(track(), t=True), track(ready=1), {"state": "bcw"}, "bcw"):
      self.assertEqual(self.feed(row), (), row)
    for x in (-.2, 0, .2):
      self.assertFalse(self.feed(track(x=x)))

  def test_disagreement_never_fabricates_or_refreshes_a_position(self):
    old = self.feed(track())[0]
    for t, x in ((350, .18), (400, .24), (450, 1.0), (500, 2.0)):
      p = self.feed(track(ms=t, x=x), ms=t)[0]
      self.assertIs(p, old)
      self.assertEqual(p.sample_ns, 300*MS)
    self.assertFalse(self.feed(track(ms=550, x=2.5), ms=550))
    self.assertGreater(self.feed(track(ms=650, x=3.0, stable="front"), ms=650)[0].dRel, 0)

  def test_track_restart_and_independent_sides(self):
    self.feed(track(), track(y=-3, side="R"))
    points = self.feed(track(ms=500, start=305, x=1), track(ms=500, x=.1, y=-3, side="R"), ms=500)
    self.assertEqual([p.trackId for p in points], [2001])
    self.assertFalse(self.feed(track("dot", ms=505), ms=505))

  def test_expiration_even_with_no_new_radar_or_repeated_payload(self):
    native = object()
    self.radar.points = [native]
    self.assertEqual(len(self.feed(track())), 2)
    self.filter.observe(payload(track()), 540*MS)
    stamp, points = self.filter.snapshot(None, 300*MS+TTL-1, .549)
    self.assertEqual((stamp, len(points)), (.3, 2))
    self.assertEqual(self.filter.snapshot(None, 300*MS+TTL, .55), (.3, (native,)))
    self.assertEqual(self.feed(track(), ms=551), (native,))
    self.assertEqual(self.radar.points, [native])

  def test_delayed_payload_cannot_rewind_an_active_track(self):
    self.assertTrue(self.feed(track(ms=480, start=220), ms=480))
    self.assertFalse(self.feed(track(ms=450, start=220), ms=490))
    self.assertTrue(self.feed(track(ms=500, start=220), ms=500))
    self.assertFalse(self.feed(track(ms=510, start=0), ms=510))

  def test_rollback_and_radar_errors(self):
    self.feed(track())
    self.assertFalse(self.filter.snapshot(None, 299*MS, .299)[1])
    self.radar.errors.canError = True
    self.assertFalse(self.feed(track()))
    self.radar.errors.canError = False
    self.assertFalse(self.filter.snapshot(self.radar, 320*MS, .32)[1])

  def test_round_trip_and_bad_payload_withdrawal(self):
    self.assertEqual(read_display(payload(track()))[2]["L"], track())
    for bad in (b"", b"not json", b"{}", b"[]", json.dumps(dict(schema=TAG, rows=[], rear_tracks=[]))):
      self.assertTrue(self.feed(track()))
      self.filter.observe(bad, 310*MS)
      self.assertFalse(self.filter.snapshot(None, 310*MS, .31)[1])

  def test_live_symmetric_filter_and_unchanged_c4(self):
    for side in ("L", "R"):
      ri, ui = RadarInterface(), pages.SpasMonitor()
      self.filter.clear()
      for i in range(13):
        event = cycle(i, left=int(side == "L"), right=int(side == "R"),
                      base=0x270 if side == "L" else 0x288, slot=18 if i < 7 else 23)
        data = ri.update(event)
        now = event.logMonoTime
        ui.observe_xy(data)
        self.filter.observe(data, now)
        points = self.filter.snapshot(self.radar, now, now/1e9)[1]
        if i >= 2:
          cue = ui.rear_markers(now)["LR".index(side)][0]
          if side == "R":
            self.assertEqual((cue.state, cue.zone), ("bcw", None))
          else:
            self.assertEqual(cue.zone, None if i < 6 else "rear" if i < 12 else "front")
        if i < 6 or i == 11:
          self.assertFalse(points)
        else:
          self.assertEqual(len(points), 1)
          self.assertEqual(points[0].dRel > 0, i == 12)
          self.assertEqual(points[0].yRel > 0, side == "L")


if __name__ == "__main__":
  unittest.main()
