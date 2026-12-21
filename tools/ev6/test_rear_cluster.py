import json
import unittest

from types import SimpleNamespace

from openpilot.system.manager.ev6_research.radar_interface import (
  RearClusterSmoother, read_display, read_rear_cluster, rear_cluster_points)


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


def point(track_id=2001, x=-2.0, y=-3.3, nominal=False):
  return SimpleNamespace(measured=True, trackId=track_id, radarSource="rearScan", dRel=x, yRel=y,
                         nominal=nominal)


class TestRearClusterSmoother(unittest.TestCase):
  def feed(self, smoother, xs, t0=0.0, track_id=2001, y=-3.3):
    return [smoother.update((point(track_id, x, y),), t0 + 0.04 * i)[0].dRel
            for i, x in enumerate(xs)]

  def test_boundary_jitter_no_flicker(self):
    # x jittering across the quadrant boundary never switches the slot.
    smoother = RearClusterSmoother()
    out = self.feed(smoother, [-1.5, -0.7, 0.71, -0.7, 0.8, -0.75, 0.71, -1.2])
    self.assertTrue(all(x < 0 for x in out), out)
    self.assertTrue(all(x <= -0.4 for x in out), out)  # outside opendbc deadband

  def test_switch_after_sustained_crossing(self):
    smoother = RearClusterSmoother()
    out = self.feed(smoother, [-2.0, -1.2, 1.2, 1.6, 2.0, 2.4, 2.8, 3.2])
    self.assertTrue(all(x < 0 for x in out[:6]), out)   # held rear while pending/blending
    self.assertGreater(out[6], 0)                        # switches once filtered x crosses
    self.assertTrue(all(b > a for a, b in zip(out[6:], out[7:])), out)

  def test_low_pass_convergence(self):
    smoother = RearClusterSmoother()
    out = self.feed(smoother, [-4.5, -3.5, -3.5, -3.5, -3.5, -3.5])
    self.assertEqual(out[0], -4.5)
    self.assertAlmostEqual(out[1], -4.05)                # capped correction step
    self.assertTrue(all(b > a for a, b in zip(out[1:], out[2:])), out)
    self.assertAlmostEqual(out[-1], -3.5, delta=0.05)

  def test_nominal_to_track_blends_not_snaps(self):
    # Nominal point -> acquired track: glide forward over ~0.5 s, no snap.
    smoother = RearClusterSmoother()
    for i in range(3):
      smoother.update((point(x=-4.5, nominal=True),), 0.04 * i)
    out = [smoother.update((point(x=-0.71),), 0.12 + 0.04 * i)[0].dRel for i in range(20)]
    steps = [b - a for a, b in zip(out, out[1:])]
    self.assertTrue(all(0 < s <= 0.6 for s in steps[:6]), out)  # continuous forward glide
    self.assertAlmostEqual(out[-1], -0.71, delta=0.12)  # alpha-beta steady-state offset

  def test_genuinely_new_track_jump_snaps(self):
    smoother = RearClusterSmoother()
    out = self.feed(smoother, [-12.0, 3.5])
    self.assertEqual(out[1], 3.5)

  def test_dropout_hold_and_expiry(self):
    smoother = RearClusterSmoother()
    smoother.update((point(x=-2.0),), 0.0)
    held = smoother.update((), 0.2)
    self.assertEqual([(p.trackId, p.dRel) for p in held], [(2001, -2.0)])
    self.assertEqual(smoother.update((), 0.31), ())
    # After expiry a returning point starts fresh (no stale quadrant hold).
    out = smoother.update((point(x=1.2),), 0.4)
    self.assertEqual(out[0].dRel, 1.2)

  def test_per_side_independence(self):
    smoother = RearClusterSmoother()
    smoother.update((point(2000, -2.0, 3.3), point(2001, -2.0, -3.3)), 0.0)
    # Right side crosses clearly; left side keeps jittering at the boundary.
    for i, (lx, rx) in enumerate([(0.71, 1.2), (-0.7, 1.6), (0.71, 2.0),
                                  (-0.7, 2.4), (0.71, 2.8), (-0.7, 3.2)]):
      out = smoother.update((point(2000, lx, 3.3), point(2001, rx, -3.3)), 0.04 * (i + 1))
    by_id = {p.trackId: p.dRel for p in out}
    self.assertLess(by_id[2000], 0)
    self.assertGreater(by_id[2001], 0)

  def test_velocity_estimation_and_extrapolation(self):
    # Vehicle closing at 2 m/s: vx estimate converges and output() between
    # payload frames advances monotonically (continuous forward motion).
    smoother = RearClusterSmoother()
    out = self.feed(smoother, [-4.5 + 0.08 * i for i in range(40)])
    self.assertTrue(all(b > a for a, b in zip(out, out[1:])), out)
    self.assertAlmostEqual(smoother._state[2001]["vx"], 2.0, delta=0.3)
    t_last = 0.04 * 39
    extrap = [smoother.output(t_last + 0.05 * i)[0].dRel for i in range(5)]
    self.assertTrue(all(b > a for a, b in zip(extrap, extrap[1:])), extrap)
    self.assertAlmostEqual(extrap[-1] - extrap[0], 2.0 * 0.2, delta=0.1)

  def test_nominal_point_drifts_forward_and_caps(self):
    smoother = RearClusterSmoother()
    out = [smoother.update((point(x=-4.5, nominal=True),), 0.04 * i)[0].dRel
           for i in range(150)]  # 6 s of BCW with no track
    self.assertTrue(all(b >= a for a, b in zip(out, out[1:])), out)
    self.assertGreater(out[25], -4.5)                    # drifting, not fixed
    self.assertAlmostEqual(out[-1], RearClusterSmoother.NOMINAL_CAP_X, delta=0.01)

  def test_track_lost_to_nominal_keeps_position(self):
    # Track near the side, then BCW-only nominal measurements: the icon
    # must not snap back to the fixed nominal rear position.
    smoother = RearClusterSmoother()
    self.feed(smoother, [-2.5 + 0.08 * i for i in range(15)])
    out = [smoother.update((point(x=-4.5, nominal=True),), 0.6 + 0.04 * i)[0].dRel
           for i in range(10)]
    self.assertTrue(all(x > -2.0 for x in out), out)

  def test_far_front_track_lost_restarts_nominal(self):
    # Second-lane vehicle tracked well front, then BCW-only nominal: the
    # icon restarts at the nominal rear point instead of freezing front.
    smoother = RearClusterSmoother()
    self.feed(smoother, [6.0 + 0.08 * i for i in range(10)])
    out = smoother.update((point(x=-4.5, nominal=True),), 0.4)[0].dRel
    self.assertEqual(out, -4.5)

  def test_front_hold_extrapolates_then_expires(self):
    # Passing vehicle, measurements stop alongside: extrapolated hold
    # bridges up to 1.0 s toward corner takeover, then the icon drops.
    smoother = RearClusterSmoother()
    self.feed(smoother, [-2.5 + 0.08 * i for i in range(40)])  # ends x ~0.6, vx ~2
    t_last = 0.04 * 39
    held = smoother.output(t_last + 0.9)
    self.assertEqual(len(held), 1)
    self.assertGreater(held[0].dRel, 0.6)                # kept moving forward
    self.assertEqual(smoother.output(t_last + 1.05), ())

  def test_slow_rear_dropout_hold_stays_short(self):
    # Pacing vehicle behind (vx ~0): only the 0.3 s dropout hold applies.
    smoother = RearClusterSmoother()
    self.feed(smoother, [-4.5] * 10)
    self.assertEqual(len(smoother.output(0.36 + 0.25)), 1)
    self.assertEqual(smoother.output(0.36 + 0.35), ())

  def test_read_rear_cluster_with_smoother(self):
    smoother = RearClusterSmoother()
    payload = json.dumps(dict(schema="EV6_XY_V1", rows=[], bcw_sides={"R": True},
                              rear_tracks={"R": track("dot", -4.0, -3.6)})).encode()
    points = read_rear_cluster(payload, smoother, 0.0)
    self.assertEqual([(p.trackId, p.dRel, p.yRel) for p in points], [(2001, -4.5, -3.3)])
    # Malformed payload still returns () and does not raise; it also clears
    # the smoother so no stale nominal icon keeps drifting.
    self.assertEqual(read_rear_cluster(b"not json", smoother, 0.04), ())
    self.assertEqual(smoother.output(0.08), ())


if __name__ == "__main__":
  unittest.main()
