import json
import unittest

from openpilot.system.manager.ev6_research.radar_interface import read_display, rear_cluster_points


def track(state="bcw", x=-3.0, y=3.6, **extra):
  return dict(state=state, scan_x_est_m=x, scan_y_est_m=y, **extra)


class TestRearClusterPoints(unittest.TestCase):
  def test_bcw_and_follow_both_sides(self):
    points = rear_cluster_points({"L": track("bcw", -3.0, 3.6), "R": track("follow", -5.0, -3.6)})
    self.assertEqual([(p.trackId, p.radarSource, p.dRel, p.yRel, p.measured) for p in points],
                     [(2000, "rearScan", -3.0, 3.6, True), (2001, "rearScan", -5.0, -3.6, True)])

  def test_dot_and_missing_never_fill(self):
    self.assertEqual(rear_cluster_points({"L": track("dot"), "R": None}), ())
    self.assertEqual(rear_cluster_points(None), ())
    self.assertEqual(rear_cluster_points({}), ())

  def test_geometry_gates(self):
    for row in (track(x=-0.2), track(x=2.0), track(x=-25.6), track(y=1.3), track(y=6.4),
                track(y=-3.6),  # left track with right-side lateral sign
                track(x=float("nan")), track(y=float("inf")), track(x="-3.0"), track(x=True),
                {"state": "bcw"}, "bcw"):
      self.assertEqual(rear_cluster_points({"L": row}), (), row)
    self.assertEqual(len(rear_cluster_points({"L": track(x=-25.5, y=6.3)})), 1)

  def test_left_scan_zone_not_required(self):
    # C4 left-zone readiness is a display gate; BCW state is the cluster gate.
    self.assertEqual(len(rear_cluster_points({"L": track(scan_zone={"ready": False})})), 1)

  def test_payload_round_trip_and_malformed(self):
    payload = json.dumps(dict(schema="EV6_XY_V1", rows=[],
                              rear_tracks={"L": track(), "R": track("dot", -4.0, -3.6)})).encode()
    _, _, tracks = read_display(payload)
    self.assertEqual([p.trackId for p in rear_cluster_points(tracks)], [2000])
    for bad in (b"", b"not json", b"{}", json.dumps(dict(schema="EV6_XY_V1", rows=[], rear_tracks=[])).encode()):
      _, _, tracks = read_display(bad)
      self.assertEqual(rear_cluster_points(tracks), ())


if __name__ == "__main__":
  unittest.main()
