"""The hint for overtaking: when it comes, and all that has to stop it."""
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

from openpilot.cereal import custom, messaging
from openpilot.sunnypilot.selfdrive.controls.lib import overtake_hint as oh

KPH = 1 / 3.6
LEFT = custom.OnroadEventSP.EventName.overtakeLeft


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure)


def point(d, y, faster=0.0, ours=90):
  return vehicle(d, y, (ours + faster) * KPH)


class Drive:
  def __init__(self, speed=90, set_speed=110, lead=90, gap=40.0, points=(), **car):
    self.CS = Obj(**({"vEgo": speed * KPH, "vCruise": set_speed, "leftBlinker": False, "rightBlinker": False, "brakePressed": False,
                      "leftBlindspot": False, "steeringAngleDeg": 0.0} | car))
    self.lead = Obj(present=True, dRel=gap, vLead=lead * KPH)
    self.model = Obj(laneLines=[Obj(y=[y]) for y in (-5.2, -1.7, 1.7, 5.2)], laneLineProbs=[0.8] * 4, roadEdges=[Obj(y=[-6.5]), Obj(y=[6.5])],
                     roadEdgeStds=[0.2, 0.2])
    self.active, self.points, self.radar, self.t, self.heard = True, points, True, 0.0, []
    self.corner = True
    with mock.patch.object(oh, "Params"):
      self.hint = oh.OvertakeHint(Obj(carFingerprint="KIA_EV6"))
    self.hint.receive = self.receive

  def receive(self):
    if self.radar:
      self.hint.around.take(Obj(vehicles=self.points, front=True, corner=self.corner), self.t)

  def go(self, seconds):
    sm = {"carState": self.CS, "radarState": Obj(leadOne=self.lead), "modelV2": self.model, "carControl": Obj(latActive=self.active)}
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      self.hint.update(sm, Obj(add=lambda name: self.heard.append((round(self.t, 1), name))), self.t)
    return len(self.heard)


class TestHint(unittest.TestCase):
  def test_after_five_seconds_and_not_all_the_time(self):
    drive = Drive()
    self.assertEqual(drive.go(4.9), 0)
    self.assertEqual(drive.go(24), 1)
    self.assertEqual(drive.heard[0][1], LEFT)
    self.assertEqual(drive.go(10), 2)

  def test_only_behind_a_slow_car(self):
    for drive in (Drive(lead=100), Drive(set_speed=75, speed=72, lead=66), Drive(speed=60, lead=60), Drive(gap=120.0), Drive(leftBlinker=True),
                  Drive(brakePressed=True), Drive(set_speed=255)):  # 9 %, 12 % but only 9 km/h, slow road, far ahead
      self.assertEqual(drive.go(20), 0)
    drive = Drive()
    drive.active = False
    self.assertEqual(drive.go(20), 0)

  def test_the_left_lane(self):
    for y, probs, edge, width in ((-3.0, [0.8] * 4, 0.2, -5.2), (-6.5, [0.1, 0.8, 0.8, 0.8], 0.9, -5.2), (-6.5, [0.8] * 4, 0.2, -3.6)):
      drive = Drive()
      drive.model.roadEdges[0].y, drive.model.laneLineProbs, drive.model.roadEdgeStds[0], drive.model.laneLines[0].y = [y], probs, edge, [width]
      self.assertEqual(drive.go(20), 0)

  def test_cars_behind(self):
    #      m behind, m left, km/h faster: hint?
    # at 90 km/h: 25 m between the cars, and 10 s until it is here
    for d, y, faster, hint in ((-30, 3.3, -5, 0), (-30, 3.3, 0, 0), (-36, 3.3, 0, 1), (-36, 3.3, -10, 1), (-36, 3.3, 8, 0), (-40, 3.3, 8, 1), (-36, 3.3, 12, 0),
                               (-60, 3.3, 15, 1), (-60, 3.3, 20, 0), (-80, 3.3, 20, 1), (-80, 3.3, 30, 0), (-100, 3.3, 30, 1),
                               (-100, 3.3, 40, 0), (-80, 6.5, 40, 0), (-40, 0.0, 0, 1), (-40, -3.3, 30, 1), (-5, 3.3, 0, 0), (-30, 3.3, -90, 1)):
      with self.subTest(d=d, y=y, faster=faster):
        self.assertEqual(Drive(points=[point(d, y, faster)]).go(8), hint)
    self.assertEqual(Drive(leftBlindspot=True).go(8), 0)

  def test_cars_ahead(self):
    for d, slower, hint in ((5, 0, 0), (40, 0, 0), (40, 15, 1), (90, 0, 1), (40, -90, 0)):  # beside, as slow as the one ahead, faster, far, it stands there
      with self.subTest(d=d, slower=slower):
        self.assertEqual(Drive(points=[point(d, 3.3, slower)]).go(8), hint)

  def test_a_bend(self):
    self.assertEqual(Drive(steeringAngleDeg=8.0).go(20), 0)
    # 2 degrees to the left: 70 m behind us our lanes are 1.8 m further left
    self.assertEqual(Drive(steeringAngleDeg=2.0, points=[point(-70, 5.6, 40)]).go(8), 0)

  def test_no_radar_is_not_an_empty_road(self):
    drive = Drive()
    drive.radar = False
    self.assertEqual(drive.go(20), 0)
    drive = Drive()
    drive.corner = False  # nothing from the corner radars
    self.assertEqual(drive.go(20), 0)

  def test_an_error_does_not_stop_the_planner(self):
    drive = Drive()
    drive.model = None
    with mock.patch.object(oh.cloudlog, "exception"):
      self.assertEqual(drive.go(20), 0)
    self.assertFalse(drive.hint.supported)

  def test_real_messages(self):
    msg = messaging.new_message("allAround")
    msg.allAround.corner = True
    v = msg.allAround.init("vehicles", 1)[0]
    v.number, v.x, v.y, v.ahead, v.sure = 3, -80, 3.3, 35, True
    drive = Drive()
    drive.hint.around.take(msg.as_reader().allAround, 5.0)
    self.assertTrue(drive.hint.around.alive(5.1))
    self.assertFalse(drive.hint.around.alive(5.5))
    drive.hint.gap.update(drive.hint.around.vehicles, 25.0, 0.0, 0.0, 5.0)
    self.assertEqual(drive.hint.gap.problem(25.0, 22.0, True, 5.0), "car behind")

  def test_the_alert(self):
    from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
    alert, = EVENTS_SP[LEFT].values()
    self.assertEqual(alert.alert_text_1, "Left Lane Clear")


if __name__ == "__main__":
  unittest.main()
