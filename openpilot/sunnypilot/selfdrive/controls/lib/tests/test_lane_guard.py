"""The lane guard: when it warns, which way it moves us, and above all when it does not."""
import unittest
from types import SimpleNamespace as Obj

import numpy as np

from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.controls.lib import lane_guard as lg

V, WIDTH = 27.0, 3.5
XS = np.linspace(0.0, 40.0, 20)


def guard(mode=lg.STEER):
  g = lg.LaneGuard(Obj(carFingerprint="KIA_EV6"))
  g.mode = mode
  return g


def model(y=0.0, drift=0.0, probs=0.9, change=0, v=V, width=WIDTH, edges=8.0, std=2.0):
  """y: m that we are right of the middle. drift: m/s to the right"""
  def at(line):
    return Obj(x=XS, y=line - y - drift / v * XS - lg.CAMERA)
  probs = probs if isinstance(probs, tuple) else (probs, probs)
  return Obj(laneLines=[at(q * width) for q in (-1.5, -0.5, 0.5, 1.5)], laneLineProbs=[0.9, *probs, 0.9], roadEdges=[at(-edges), at(edges)],
             roadEdgeStds=[std, std], meta=Obj(laneChangeState=change))


def state(v=V, left=False, right=False, pressed=False):
  return Obj(vEgo=v, leftBlinker=left, rightBlinker=right, steeringPressed=pressed)


def beside(gap, closes=0.0, kind=lg.TRUCK, side=1, number=4, sources=2, trust=10):
  """gap: m between the bodies. side: 1 right"""
  return Obj(number=number, sure=True, sources=sources, trust=trust, ahead=V, x=-2.0, length=12.0, kind=kind, y=-side * (gap + lg.HALF + lg.WIDTHS.get(kind, 0.95)),
             left=side * closes)


def run(g, seconds, see, car=None, who=None, steers=True, start=0.0, curvature=0.0):
  """see, car, who: of t. Returns [(t, warnings, accel)]"""
  out = []
  for i in range(round(seconds / 0.05)):
    t = start + i * 0.05
    g.around.take(Obj(vehicles=who(t) if who else (), front=True, corner=True), t)
    g.decide(see(t), car(t) if car else state(), steers, curvature, t)
    out.append((t, tuple(g.warn), g.accel))
  return out


def warned(out):
  return {w for _, both, _ in out for w in both if w}


def most(out):
  return max((a for _, _, a in out), key=abs)


class TestLaneGuard(unittest.TestCase):
  def test_in_the_lane_nothing(self):
    for y, drift in ((0.0, 0.0), (0.4, 0.05), (-0.4, 0.1), (0.0, 0.4)):
      out = run(guard(), 5.0, lambda t, y=y, drift=drift: model(y, drift))
      self.assertEqual((warned(out), most(out)), (set(), 0.0))

  def test_a_drift_and_back_to_the_middle(self):
    for side in (1, -1):
      with self.subTest(side=side):
        out = run(guard(), 2.5, lambda t, s=side: model(s * 0.4 * t, s * 0.4))
        first = next(t for t, both, _ in out if any(both))
        self.assertLess(first * 0.4, WIDTH / 2 - lg.HALF)  # before the line
        self.assertEqual({both.index("line") for _, both, _ in out if any(both)}, {1 if side > 0 else 0})
        self.assertLess(most(out) * side, 0.0)
        self.assertLessEqual(abs(most(out)), lg.FIRM)
        steps = np.abs(np.diff([a for _, _, a in out]))
        self.assertLessEqual(steps.max(), lg.JERK_OFF * 0.05 + 1e-9)

  def test_only_a_warning(self):
    for g, steers in ((guard(lg.WARN), True), (guard(), False)):
      out = run(g, 2.5, lambda t: model(0.4 * t, 0.4), steers=steers)
      self.assertEqual((warned(out), most(out)), ({"line"}, 0.0))

  def test_the_driver_decides(self):
    def drift(t):
      return model(0.4 * t, 0.4)
    for car in (state(right=True), state(left=True), state(v=10.5)):
      out = run(guard(), 2.5, drift, lambda t, c=car: c)
      self.assertEqual((warned(out), most(out)), (set(), 0.0))
    out = run(guard(), 2.5, lambda t: model(0.4 * t, 0.4, change=log.LaneChangeState.laneChangeStarting))
    self.assertEqual((warned(out), most(out)), (set(), 0.0))
    self.assertEqual(most(run(guard(), 2.5, drift, lambda t: state(pressed=True))), 0.0)
    self.assertEqual(warned(run(guard(), 2.5, drift, curvature=1 / 100)), set())

  def test_a_line_that_is_not_seen(self):
    self.assertEqual(warned(run(guard(), 2.5, lambda t: model(0.4 * t, 0.4, probs=0.2))), set())
    # it drops while we cross it, as on 2027-01-01: that still warns, but nothing is steered by it
    out = run(guard(), 2.5, lambda t: model(0.4 * t, 0.4, probs=0.9 if t < 0.8 else 0.1))
    self.assertEqual((warned(out), most(out)), ({"line"}, 0.0))
    # where we would go to has to be seen too
    self.assertEqual(most(run(guard(), 2.5, lambda t: model(0.4 * t, 0.4, probs=(0.1, 0.9)))), 0.0)

  def test_a_road_without_lines(self):
    out = run(guard(), 2.5, lambda t: model(0.4 * t, 0.4, probs=0.1, edges=1.75, std=0.2))
    self.assertEqual((warned(out), most(out)), ({"line"}, 0.0))

  def test_from_40_on(self):
    for kph, want in ((39.5, set()), (41.0, {"line"})):
      v = kph / 3.6
      self.assertEqual(warned(run(guard(), 2.5, lambda t, v=v: model(0.4 * t, 0.4, v=v), lambda t, v=v: state(v=v))), want)

  def test_it_ends(self):
    out = run(guard(), 20.0, lambda t: model(1.1, 0.0))
    self.assertLess(sum(any(both) for _, both, _ in out) * 0.05, lg.ENOUGH + 0.5)
    on = [t for t, _, a in out if a]
    self.assertLess(min(t for t, _, a in out if not a and t > on[0] + 0.1), lg.LONGEST + 1.5)

  def test_somebody_beside_us(self):
    for side in (1, -1):
      with self.subTest(side=side):
        out = run(guard(), 2.5, lambda t: model(), who=lambda t, s=side: [beside(1.6 - 0.6 * t, 0.6, side=s)])
        self.assertEqual(warned(out), {"side"})
        self.assertLess(most(out) * side, 0.0)
        # a truck that only drives close: over a little, without a word
        out = run(guard(), 3.0, lambda t: model(), who=lambda t, s=side: [beside(0.6, side=s)])
        self.assertEqual(warned(out), set())
        self.assertLess(most(out) * side, 0.0)
        self.assertLessEqual(abs(most(out)), lg.SOFT)
    self.assertEqual(most(run(guard(), 3.0, lambda t: model(), who=lambda t: [beside(0.6), beside(0.6, side=-1, number=5)])), 0.0)
    self.assertEqual(most(run(guard(), 3.0, lambda t: model(width=2.5), who=lambda t: [beside(0.6)])), 0.0)  # no room

  def test_a_speed_that_only_the_radar_believes(self):
    """2027-01-01, 6.2 s: 1.3 m/s towards us, and the gap stayed as it was"""
    self.assertEqual(warned(run(guard(), 3.0, lambda t: model(), who=lambda t: [beside(1.2, 1.3, kind=2)])), set())

  def test_an_echo_beside_us(self):
    self.assertEqual(warned(run(guard(), 2.5, lambda t: model(), who=lambda t: [beside(1.6 - 0.6 * t, 0.6, trust=3)])), set())

  def test_closed_loop(self):
    """The driving model holds a wrong middle 1.2 m to the right. With the correction we stay farther from there, and nothing swings"""
    far = []
    for mode in (lg.WARN, lg.STEER):
      g, y, psi, k, ys = guard(mode), 0.0, 0.0, 0.0, []
      for i in range(400):
        t = i * 0.05
        want = 2 * ((1.2 if t > 3.0 else 0.0) - y - psi * V * 2.0) / (V * 2.0) ** 2
        g.decide(model(y, psi * V), state(), True, k, t)
        k += (want + g.accel / V ** 2 - k) * 0.05 / 0.35
        psi += k * V * 0.05
        y += psi * V * 0.05
        ys.append(y)
      far.append(max(ys))
      self.assertGreater(min(ys), -0.05)
    self.assertLess(far[1], far[0] - 0.15)

  def test_the_last_limit(self):
    def sm(accel, age=5):
      return type("SM", (dict,), {"frame": 100, "recv_frame": {"longitudinalPlanSP": 100 - age}})(longitudinalPlanSP=Obj(laneGuard=Obj(accel=accel)))
    self.assertAlmostEqual(lg.correction(sm(0.3), state()), 0.3 / V ** 2)
    self.assertAlmostEqual(lg.correction(sm(-9.0), state()), -lg.FIRM / V ** 2)
    for q in (lg.correction(sm(0.3, 50), state()), lg.correction(sm(float("nan")), state()), lg.correction(sm(0.3), state(pressed=True)),
              lg.correction(sm(0.3), state(left=True)), lg.correction(sm(0.3), state(v=10.0)), lg.correction(sm(0.0), state())):
      self.assertEqual(q, 0.0)

  def test_an_error_switches_it_off(self):
    g = guard()
    g.accel, g.read = 0.3, 1e9
    g.update({}, [], 0.0)
    self.assertEqual((g.supported, g.accel), (False, 0.0))


if __name__ == "__main__":
  unittest.main()
