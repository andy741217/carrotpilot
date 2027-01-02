"""The gap in the left lane while we signal: when to wait, and what is said of it"""
import math
import unittest
from types import SimpleNamespace as Obj

from openpilot.selfdrive.car.all_aroundd import Fusion
from openpilot.sunnypilot.selfdrive.controls.lib import merge_gap as mg
from openpilot.sunnypilot.selfdrive.controls.lib.around_alerts import AroundAlerts, Merge

WAIT, SEEN, BESIDE, NOBODY = mg.WAIT, mg.SEEN, mg.BESIDE, mg.NOBODY


def vehicle(number, back=None, ahead=None, speed=20.0, y=3.5, sure=True):
  """back: m between its front and our rear bumper. ahead: m from our front to its rear bumper"""
  return Obj(number=number, x=-back - mg.CARS + 2.1 if back is not None else ahead + 2.1, y=y, ahead=speed, left=0.0, accel=0.0, sure=sure, kind=2, sources=2)


class TestMergeGap(unittest.TestCase):
  def see(self, *cars, v=20.0, blinker=True, alive=True, cycles=20):
    gap = mg.MergeGap()
    for i in range(cycles):
      gap.update(cars, v, 0.0, blinker, alive, 10.0 + i / 20)
    return gap.show

  def test_only_while_we_signal_and_drive(self):
    car = vehicle(1, back=50, speed=30)
    self.assertIsNone(self.see(car, blinker=False))
    self.assertIsNone(self.see(car, v=8.0))
    self.assertIsNone(self.see(car, alive=False))
    self.assertEqual(self.see(car)[0], WAIT)

  def test_a_faster_one_behind(self):
    state, away, faster, arrives, gap, _ = self.see(vehicle(1, back=62, speed=29.7))
    self.assertEqual(state, WAIT)
    self.assertAlmostEqual(away, 62, delta=0.5)
    self.assertAlmostEqual(arrives, 62 / 9.7, delta=0.1)
    self.assertTrue(math.isnan(gap))
    self.assertEqual(mg.words(state, away, faster, arrives, gap, math.nan), ["左後 62 m，快 35 km/h", "約 6 秒到，等它過"])
    self.assertEqual(self.see(vehicle(1, back=70, speed=22))[0], SEEN)

  def test_too_close_though_not_faster(self):
    self.assertEqual(self.see(vehicle(1, back=10, speed=20))[0], WAIT)
    self.assertEqual(self.see(vehicle(1, back=40, speed=18))[0], SEEN)

  def test_beside(self):
    self.assertEqual(self.see(vehicle(1, back=-4, speed=20))[0], BESIDE)

  def test_the_gap_and_how_it_changes(self):
    for front, rear, word in ((24, 18, "正在變大"), (18, 21, "正在縮小"), (20, 20, "大小不變")):
      show = self.see(vehicle(1, ahead=40, speed=front), vehicle(2, back=45, speed=rear))
      self.assertAlmostEqual(show[4], 40 + 45 + 4.7, delta=0.6)
      self.assertEqual(mg.words(*show)[1], word)

  def test_what_does_not_count(self):
    others = vehicle(1, back=50, speed=30, y=7.5), vehicle(2, back=50, speed=30, y=-3.5), vehicle(3, back=50, speed=30, sure=False), \
      vehicle(4, ahead=30, speed=-25), vehicle(5, ahead=30, speed=0)
    show = self.see(*others)
    self.assertEqual(show[0], NOBODY)
    self.assertIn("自己再確認", mg.words(*show)[1])

  def test_out_of_the_radars(self):
    from tools.ev6.test_all_around import corner
    fusion, cs = Fusion(), Obj(vEgo=20.0, steeringAngleDeg=0.0, leftBlinker=True, rightBlinker=False)
    for i in range(30):
      fusion.frame(10 + i / 20, 0x279, corner(1, -60 + i * 0.5, 3.5, 30.0, 0.0))
      merge = fusion.step(10 + i / 20, cs).as_reader().allAround.merge
    self.assertTrue(merge.on)
    self.assertEqual(merge.state, WAIT)
    reader = Merge()
    reader.take(fusion.step(11.5, cs).as_reader().allAround, 11.5)
    self.assertEqual(reader.merge, WAIT)
    self.assertTrue(reader.alive(11.5))
    cs.leftBlinker = False
    for i in range(30, 60):
      merge = fusion.step(10 + i / 20, cs).as_reader().allAround.merge
    self.assertFalse(merge.on)

    def fail(*args):
      raise ValueError
    cs.leftBlinker, fusion.merge.update = True, fail
    fusion.frame(13.0, 0x279, corner(1, -45, 3.5, 30.0, 0.0))
    out = fusion.step(13.0, cs).as_reader().allAround
    self.assertFalse(out.merge.on)
    self.assertTrue(out.corner)

  def test_to_the_right(self):
    """A ramp that joins from the left. The same as to the left, mirrored, also in a bend"""
    for steer in (4.0, 0.0):
      shows = []
      for right in (False, True):
        sign = -1 if right else 1
        gap = mg.MergeGap()
        for i in range(20):
          gap.update((vehicle(1, back=62, speed=29.7, y=sign * 3.5), vehicle(2, ahead=30, speed=18, y=sign * 3.5)), 20.0, sign * steer, True, True,
                     10 + i / 20, right=right)
        shows.append((gap.show, gap.front))
      self.assertEqual(str(shows[0]), str(shows[1]))
    self.assertEqual(shows[0][0][0], WAIT)
    self.assertEqual(mg.words(*shows[1][0], right=True)[0], "右後 62 m，快 35 km/h")
    # the lamp goes over to the other side at once
    gap = mg.MergeGap()
    gap.update((vehicle(1, back=62, speed=29.7),), 20.0, 0.0, True, True, 10.0)
    gap.update((vehicle(1, back=62, speed=29.7),), 20.0, 0.0, True, True, 10.05, right=True)
    self.assertEqual(gap.show[0], NOBODY)

  def test_the_word_on_the_c4(self):
    from opendbc.car.structs import car
    from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
    from openpilot.cereal import custom
    name = custom.OnroadEventSP.EventName.mergeWait
    self.assertIn(name, EVENTS_SP)
    alerts, seen = AroundAlerts(Obj(carFingerprint="KIA_EV6")), []
    alerts.receive = lambda: None
    alerts.params = Obj(get_bool=lambda key: True)
    alerts.around.alive = lambda now: True
    sm = {"carState": Obj(gearShifter=car.CarState.GearShifter.drive)}
    alerts.around.right = False
    for state in (SEEN, WAIT):
      alerts.around.merge = state
      alerts.update(sm, Obj(add=seen.append), 10.0)
      self.assertEqual(seen, [name] if state == WAIT else [])


if __name__ == "__main__":
  unittest.main()
