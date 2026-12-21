import json
import unittest

from openpilot.system.manager.ev6_research.radar_interface import read_display, read_rear_cluster, rear_cluster_points


def track(state="bcw", x=-3.0, y=3.6, **extra):
  return dict(state=state, scan_x_est_m=x, scan_y_est_m=y, **extra)


class TestRearClusterPoints(unittest.TestCase):
  def test_bcw_and_follow_both_sides_calibrated(self):
    points = rear_cluster_points({"L": track("bcw", -3.0, 3.6), "R": track("follow", -5.0, -3.6)})
    self.assertEqual([(p.trackId, p.radarSource, p.dRel, p.yRel, p.measured) for p in points],
                     [(2000, "rearScan", -3.5, 4.1, True), (2001, "rearScan", -5.5, -4.1, True)])

  def test_front_handoff_and_deadband(self):
    # Side-front passes through for LF/RF; near the origin the rear slot holds.
    self.assertEqual(rear_cluster_points({"L": track(x=3.0)} )[0].dRel, 3.5)
    self.assertEqual(rear_cluster_points({"L": track(x=15.0)} )[0].dRel, 15.0)  # capped
    for x in (-0.2, 0.0, 0.2):
      self.assertEqual(rear_cluster_points({"L": track(x=x)})[0].dRel, -0.7, x)
    self.assertEqual(rear_cluster_points({"L": track(x=0.21)})[0].dRel, 0.71)

  def test_bcw_nominal_until_track_acquires(self):
    # Fresh BCW with no usable track: nominal rear point, both sides.
    points = rear_cluster_points({"L": track("dot"), "R": None}, {"L": True, "R": True})
    self.assertEqual([(p.trackId, p.dRel, p.yRel) for p in points],
                     [(2000, -4.5, 3.3), (2001, -4.5, -3.3)])
    # A usable track wins over the nominal point; stale BCW gives nothing.
    points = rear_cluster_points({"L": track(x=-1.75, y=2.76)}, {"L": True})
    self.assertEqual([(p.dRel, p.yRel) for p in points], [(-2.25, 3.26)])
    self.assertEqual(rear_cluster_points({}, {"L": False, "R": 1}), ())
    self.assertEqual(rear_cluster_points(None, {"L": True})[0].trackId, 2000)

  def test_dot_and_missing_never_fill_without_bcw(self):
    self.assertEqual(rear_cluster_points({"L": track("dot"), "R": None}), ())
    self.assertEqual(rear_cluster_points(None), ())
    self.assertEqual(rear_cluster_points({}), ())

  def test_over_lateral_track_clamped_not_nominal(self):
    # Second-lane track beyond the 6.3 m field limit: keep its real x and
    # clamp lateral to the edge instead of the fixed BCW nominal point.
    points = rear_cluster_points({"R": track(x=-1.25, y=-6.5)}, {"R": True})
    self.assertEqual([(p.dRel, p.yRel) for p in points], [(-1.75, -6.3)])
    point = rear_cluster_points({"L": track(x=3.0, y=9.0)})[0]
    self.assertEqual((point.dRel, point.yRel), (3.5, 6.3))

  def test_geometry_gates(self):
    for row in (track(x=15.1), track(x=-25.6), track(y=1.3), track(y=9.1),
                track(y=-3.6),  # left track with right-side lateral sign
                track(x=float("nan")), track(y=float("inf")), track(x="-3.0"), track(x=True),
                {"state": "bcw"}, "bcw"):
      self.assertEqual(rear_cluster_points({"L": row}), (), row)
    point = rear_cluster_points({"L": track(x=-25.5, y=6.3)})[0]
    self.assertEqual((point.dRel, point.yRel), (-25.5, 6.3))  # both clamped

  def test_left_scan_zone_not_required(self):
    # C4 left-zone readiness is a display gate; BCW state is the cluster gate.
    self.assertEqual(len(rear_cluster_points({"L": track(scan_zone={"ready": False})})), 1)

  def test_payload_round_trip_and_malformed(self):
    payload = json.dumps(dict(schema="EV6_XY_V1", rows=[], bcw_sides={"L": True, "R": False},
                              rear_tracks={"L": track(), "R": track("dot", -4.0, -3.6)})).encode()
    _, _, tracks = read_display(payload)
    self.assertEqual([p.trackId for p in rear_cluster_points(tracks)], [2000])
    self.assertEqual([p.trackId for p in read_rear_cluster(payload)], [2000])
    for bad in (b"", b"not json", b"{}", json.dumps(dict(schema="EV6_XY_V1", rows=[], rear_tracks=[])).encode()):
      _, _, tracks = read_display(bad)
      self.assertEqual(rear_cluster_points(tracks), ())
      self.assertEqual(read_rear_cluster(bad), ())


if __name__ == "__main__":
  unittest.main()
