"""Who comes up beside us in town: told only when we go there, also when he is hidden for a moment"""
import unittest
from types import SimpleNamespace as Obj

from openpilot.sunnypilot.selfdrive.controls.lib import scooter_guard as sg


def one(x, y=-2.3, speed=8.0, number=3, trust=10, sources=2, left=0.0):
  return Obj(number=number, x=x, y=y, ahead=speed, left=left, sure=True, trust=trust, sources=sources)


def run(see, seconds=3.0, v=5.0, left=False, right=True, steer=0.0, corner=True):
  """see: of s, the vehicles. Returns [(s, left, right, hidden)]"""
  g, out = sg.ScooterGuard(Obj(carFingerprint="KIA_EV6")), []
  for i in range(round(seconds * 20)):
    t = i / 20
    g.around.take(Obj(vehicles=see(t), front=True, corner=corner), t)
    told = g.decide(Obj(vEgo=v, steeringAngleDeg=steer, leftBlinker=left, rightBlinker=right), t)
    out.append((t, *told, g.hidden[told[1]]))
  return out


def told(out):
  return any(q[1] for q in out), any(q[2] for q in out)


class TestScooterGuard(unittest.TestCase):
  def comes(self, t):
    return [one(-20.0 + 3.0 * t)]

  def test_only_when_we_go_there(self):
    self.assertEqual(told(run(self.comes)), (False, True))
    self.assertEqual(told(run(self.comes, right=False)), (False, False))
    self.assertEqual(told(run(self.comes, left=True, right=False)), (False, False))  # he is on the other side
    self.assertEqual(told(run(self.comes, left=True)), (False, False))  # hazard lights
    self.assertEqual(told(run(self.comes, right=False, steer=-60.0)), (False, True))  # the wheel says it
    self.assertEqual(told(run(self.comes, right=False, steer=-20.0)), (False, False))
    self.assertEqual(told(run(lambda t: [one(-20.0 + 3.0 * t, y=2.3)], left=True, right=False)), (True, False))

  def test_who_counts(self):
    for see in (lambda t: [one(-20.0 + 3.0 * t, y=-0.5)],   # behind us in our lane
                lambda t: [one(-20.0 + 3.0 * t, y=-5.5)],   # far to the side
                lambda t: [one(-15.0, speed=5.0)],          # follows
                lambda t: [one(-3.0 - 5.0 * t, speed=0.0)],  # parked
                lambda t: [one(-3.0 - 10.0 * t, speed=-5.0)],  # comes towards us
                lambda t: [one(-20.0 + 3.0 * t, trust=3)], lambda t: []):
      self.assertEqual(told(run(see)), (False, False))
    self.assertEqual(told(run(lambda t: [one(-3.0, speed=5.0)])), (False, True))  # drives beside us
    self.assertEqual(told(run(self.comes, corner=False)), (False, False))

  def test_who_goes_by_on_the_other_side(self):
    """2027-01-02: we wait to turn left with the nose to the left. They come from behind on our left, and pass on our right"""
    for aside, want in ((-3.0, False), (-0.2, True), (0.3, True)):
      see = lambda t, a=aside: [one(-26.0 + 8.0 * t, y=5.0 + a * t if a < -1 else 2.5 + a * t, left=a)]  # noqa: E731
      self.assertEqual(told(run(see, v=0.0, left=True, right=False))[0], want, aside)

  def test_above_40_only_the_gap(self):
    for y, want in ((-2.2, True), (-3.5, False)):
      self.assertEqual(told(run(lambda t, y=y: [one(-20.0 + 3.0 * t, y=y, speed=16.0)], v=13.0))[1], want)

  def test_hidden_behind_a_truck(self):
    out = run(lambda t: [one(-20.0 + 5.0 * t, speed=10.0)] if t < 1.0 else [], seconds=6.0, right=False)
    self.assertEqual(told(out), (False, False))
    g = sg.ScooterGuard(Obj(carFingerprint="KIA_EV6"))
    words = []
    for i in range(120):
      t = i / 20
      g.around.take(Obj(vehicles=[one(-20.0 + 5.0 * t, speed=10.0)] if t < 1.0 else [], front=True, corner=True), t)
      words.append(g.decide(Obj(vEgo=5.0, steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=t > 1.5), t)[1])
      if 1.8 < t < 2.5:
        self.assertTrue(words[-1] and g.hidden[1])
    self.assertFalse(any(words[:30]))
    self.assertFalse(any(words[100:]))  # and not for ever

  def test_he_is_there_again_under_another_number(self):
    g = sg.ScooterGuard(Obj(carFingerprint="KIA_EV6"))
    for i in range(40):
      t = i / 20
      g.around.take(Obj(vehicles=[one(-20.0 + 3.0 * t, number=3 if t < 1.0 else 4)], front=True, corner=True), t)
      g.decide(Obj(vEgo=5.0, steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=True), t)
    self.assertEqual(list(g.coming), [4])

  def test_an_error_switches_it_off(self):
    g = sg.ScooterGuard(Obj(carFingerprint="KIA_EV6"))
    g.read, g.on = 1e9, True
    g.update({}, set(), 0.0)
    self.assertFalse(g.supported)


if __name__ == "__main__":
  unittest.main()
