"""Overtaking by itself: when it signals and moves over, and all that has to stop it. With the real desire helper and real messages."""
import json
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib import desire_helper as dh
from openpilot.sunnypilot.selfdrive.controls.lib import auto_overtake as ao

KPH = 1 / 3.6
STATE = log.LaneChangeState
LEVEL, POLICY = log.DriverMonitoringState.AlertLevel, log.DriverMonitoringState.MonitoringPolicy


def vehicle(d, y, speed, across=0.0, accel=0.0, number=7, sure=True, sources=2, length=4.4):
  """One of allAround. d: m from our front bumper to its rear one, negative behind us. speed, across: m/s over the ground"""
  return Obj(number=number, x=d + 2.1, y=y, ahead=speed, left=across, accel=accel, length=length, kind=2, sources=sources, sure=sure)


def point(d, y, faster=0.0):
  return vehicle(d, y, (100 + faster) * KPH)


class Drive:
  def __init__(self, on=True):
    self.CS = Obj(vEgo=100 * KPH, leftBlinker=False, rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False,
                  steeringAngleDeg=0.0, steeringPressed=False, steeringTorque=0.0, canValid=True)
    self.model = Obj(laneLines=[Obj(y=[y]) for y in (-5.2, -1.7, 1.7, 5.2)], laneLineProbs=[0.8] * 4, roadEdges=[Obj(y=[-6.5]), Obj(y=[6.5])],
                     roadEdgeStds=[0.2, 0.2])
    self.face = Obj(alertLevel=LEVEL.none, activePolicy=POLICY.vision, visionPolicyState=Obj(awarenessPercent=95))
    self.active, self.points, self.radar, self.gap = True, [], True, 50.0
    self.road, self.limit, self.map = "中山高速公路", 110, True
    self.lamp_works, self.lamp_since = True, None
    self.t, self.hint, self.changes = 0.0, False, 0
    params = Obj(get=lambda *a, **k: 0, get_bool=lambda key: on and key == ao.PARAM)
    with mock.patch.object(ao, "Params", lambda: params):
      self.auto = ao.AutoOvertake(Obj(carFingerprint="KIA_EV6", openpilotLongitudinalControl=True))
    self.auto.receive = self.receive
    self.helper = dh.DesireHelper()
    self.helper.alc.lane_change_set_timer = 0
    self.helper.alc.update_params = self.helper.lane_turn_controller.update_params = lambda: None
    self.seen = []
    self.slow_over = 1.0  # 0: it does not move
    self.place = 0.0  # m to the left

  def receive(self):
    a, self.hint, asked = self.auto, False, self.hint
    a.hint = asked
    if self.radar:
      a.take("allAround", Obj(vehicles=self.points, front=True, corner=True), self.t)
    a.take("radarState", Obj(leadOne=Obj(present=True, dRel=self.gap, vLead=80 * KPH)), self.t)
    if self.map:
      a.take("liveMapDataSP", Obj(roadName=self.road, speedLimitValid=True, speedLimit=self.limit * KPH), self.t)
    if self.auto.signal:
      self.lamp_since = self.t if self.lamp_since is None else self.lamp_since
    else:
      self.lamp_since = None
    lit = self.lamp_since is not None and self.lamp_works and self.t - self.lamp_since > 0.6
    a.take("customReservedRawData2", json.dumps({"on": "left" if self.auto.signal else "", "by": "overtake" if self.auto.signal else "",
                                                 "lit": int(lit)}).encode(), self.t)

  def go(self, seconds, change=None):
    sm = {"carState": self.CS, "carControl": Obj(latActive=self.active), "driverMonitoringState": self.face}
    for _ in range(round(seconds * 20)):
      self.t += 0.05
      if change is not None:
        change(self)
      y = self.place - (3.5 if self.place > 1.75 else 0.0)
      self.model.laneLines = [Obj(y=[q + y]) for q in (-5.2, -1.7, 1.7, 5.2)]
      self.auto.update(sm, self.model, self.helper.lane_change_state, self.t)
      # the model needs four seconds
      busy = self.helper.lane_change_state == STATE.laneChangeStarting and self.helper.lane_change_timer < 4.0
      before = self.helper.lane_change_state
      if busy and self.place < 3.5:
        self.place = 3.5 * self.slow_over * min(self.helper.lane_change_timer / 4.0, 1.0) ** 1.5
      self.helper.update(self.CS, self.active, 0.8 if busy else 0.0, overtake=self.auto.go)
      self.changes += self.helper.lane_change_state == STATE.laneChangeStarting and before != STATE.laneChangeStarting
      self.seen.append((round(self.t, 2), self.auto.signal, self.helper.desire))
    return self

  def begin(self, seconds):
    self.go(ao.FREE_FOR + 0.1)  # the left lane has been free for long enough when the hint comes
    self.hint = True
    return self.go(seconds)


class TestAutoOvertake(unittest.TestCase):
  def assertStopped(self, drive, changes=0):
    self.assertEqual((drive.auto.signal, drive.auto.go, drive.changes, drive.helper.lane_change_state, drive.helper.desire),
                     (False, False, changes, STATE.off, log.Desire.none))

  def test_signals_waits_and_changes_once(self):
    drive = Drive().begin(15)
    signal = [t for t, on, _ in drive.seen if on]
    moves = [t for t, _, desire in drive.seen if desire == log.Desire.laneChangeLeft]
    self.assertAlmostEqual(signal[0], ao.FREE_FOR + 0.15)
    self.assertGreaterEqual(moves[0] - signal[0], 4.0 + 0.6)  # from the first light on
    self.assertAlmostEqual(moves[-1] - moves[0], 4.0, delta=0.2)
    self.assertLess(signal[-1] - moves[-1], 0.3)  # and the lamp goes off with it
    self.assertStopped(drive, 1)
    self.assertStopped(drive.begin(10), 1)  # a rest
    drive.place = 0.0
    drive.go(20)
    self.assertStopped(drive.begin(15), 2)

  def test_not_before_it_was_free_for_some_time(self):
    drive = Drive()
    drive.hint = True
    self.assertFalse(drive.go(ao.FREE_FOR - 0.1).auto.signal)
    self.assertTrue(drive.go(0.3).auto.signal)

    def flickers(d):  # a car that is there again and again
      d.points[:] = [point(-4, 3.4)] if d.t % 2.0 < 0.1 else []
    drive = Drive()
    drive.hint = True
    self.assertFalse(any(on for _, on, _ in drive.go(20, flickers).seen))
    self.assertFalse(any(on for _, on, _ in drive.go(10).seen))  # the hint is too old by now

  def test_the_speed_to_begin_and_to_go_on(self):
    drive = Drive()
    drive.CS.vEgo = 82 * KPH
    drive.begin(10)
    self.assertFalse(any(on for _, on, _ in drive.seen))
    drive = Drive()
    drive.CS.vEgo = 86 * KPH
    self.assertTrue(drive.begin(1).auto.signal)
    drive.CS.vEgo = 81 * KPH
    self.assertTrue(drive.go(1).auto.signal)
    drive.CS.vEgo = 79 * KPH
    self.assertFalse(drive.go(0.1).auto.signal)

  def test_only_when_switched_on_and_asked_for(self):
    self.assertFalse(any(on for _, on, _ in Drive(on=False).begin(20).seen))
    self.assertFalse(any(on for _, on, _ in Drive().go(20).seen))

  def test_where_it_does_not_begin(self):
    for name, change in {
      "town": lambda d: setattr(d, "road", "小東路"), "ramp": lambda d: setattr(d, "road", ""), "expressway": lambda d: setattr(d, "road", "西部濱海公路"),
      "slow road": lambda d: setattr(d, "limit", 80), "no map": lambda d: setattr(d, "map", False), "no radar": lambda d: setattr(d, "radar", False),
      "slow": lambda d: setattr(d.CS, "vEgo", 75 * KPH), "blind spot": lambda d: setattr(d.CS, "leftBlindspot", True),
      "not steering": lambda d: setattr(d, "active", False), "brake": lambda d: setattr(d.CS, "brakePressed", True),
      "his own signal": lambda d: setattr(d.CS, "rightBlinker", True), "no lane": lambda d: setattr(d.model, "laneLineProbs", [0.1, 0.8, 0.8, 0.8]),
      "distracted": lambda d: setattr(d.face.visionPolicyState, "awarenessPercent", 70),
      "no face": lambda d: setattr(d.face, "activePolicy", POLICY.wheeltouch),
      "warned": lambda d: setattr(d.face, "alertLevel", LEVEL.one), "car beside": lambda d: d.points.append(point(-4, 3.4)),
      "fast car": lambda d: d.points.append(point(-95, 3.4, 50)), "car ahead there": lambda d: d.points.append(point(30, 3.4, -20)),
    }.items():
      with self.subTest(name):
        drive = Drive()
        change(drive)
        drive.begin(20)
        self.assertFalse(any(on for _, on, _ in drive.seen))
        self.assertEqual((drive.changes, drive.helper.desire), (0, log.Desire.none))

  def test_what_stops_it_while_it_signals(self):
    for name, change in {
      "stalk left": lambda d: setattr(d.CS, "leftBlinker", True), "stalk right": lambda d: setattr(d.CS, "rightBlinker", True),
      "brake": lambda d: setattr(d.CS, "brakePressed", True), "wheel": lambda d: d.CS.__dict__.update(steeringPressed=True, steeringTorque=-200),
      "fast car": lambda d: d.points.append(point(-100, 3.4, 50)), "radar gone": lambda d: setattr(d, "radar", False),
      "blind spot": lambda d: setattr(d.CS, "leftBlindspot", True), "motorway ends": lambda d: setattr(d, "road", "永康交流道"),
      "looks away": lambda d: setattr(d.face.visionPolicyState, "awarenessPercent", 70), "op off": lambda d: setattr(d, "active", False),
      "line gone": lambda d: setattr(d.model, "laneLineProbs", [0.1, 0.8, 0.8, 0.8]), "lamp fails": lambda d: setattr(d, "lamp_works", False),
      "CAN": lambda d: setattr(d.CS, "canValid", False),
    }.items():
      with self.subTest(name):
        drive = Drive().begin(3)
        self.assertTrue(drive.auto.signal)
        change(drive)
        drive.go(0.4)
        self.assertFalse(drive.auto.signal)
        drive.begin(10)
        self.assertEqual(drive.changes, 0)

  def test_no_light_no_lane_change(self):
    drive = Drive()
    drive.lamp_works = False
    self.assertFalse(drive.begin(3).auto.signal)
    self.assertStopped(drive.go(10))

  def test_a_line_that_is_unclear_for_a_moment(self):
    drive = Drive().begin(3)
    drive.model.laneLineProbs = [0.1, 0.8, 0.8, 0.8]
    drive.go(0.2)
    drive.model.laneLineProbs = [0.8] * 4
    self.assertStopped(drive.go(10), 1)

  def test_a_car_from_behind_before_the_line_and_after_it(self):
    drive = Drive().begin(5.8)
    self.assertTrue(drive.auto.go and not drive.auto.over)
    drive.points.append(point(-70, 3.4, 60))
    self.assertStopped(drive.go(0.2), 1)
    self.assertTrue(drive.auto.stopped(drive.t))
    self.assertFalse(drive.go(3).auto.stopped(drive.t))
    drive = Drive().begin(7.5)  # over the line already: it goes on, and says so
    self.assertTrue(drive.auto.over)
    self.assertFalse(drive.auto.watch)
    drive.points.append(point(-70, 3.4, 60))
    drive.go(0.5)
    self.assertEqual(drive.helper.desire, log.Desire.laneChangeLeft)
    self.assertTrue(drive.auto.watch)
    drive.CS.rightBlinker = True  # but never against the driver
    drive.go(0.1)
    self.assertEqual(drive.helper.desire, log.Desire.none)
    self.assertFalse(drive.auto.watch or drive.auto.stopped(drive.t))  # he knows

  def test_stops_until_the_line_however_long_it_takes(self):
    drive = Drive()
    drive.slow_over = 0.3
    drive.begin(7.2)  # 2.5 s after the start, and still in our lane
    self.assertTrue(drive.auto.go and not drive.auto.over)
    drive.points.append(point(-70, 3.4, 60))
    self.assertStopped(drive.go(0.2), 1)

  def test_without_the_line_the_time_counts(self):
    for after, stops in ((0.9, True), (2.0, False)):
      drive = Drive()
      drive.slow_over = 0.3
      drive.begin(4.85)
      self.assertTrue(drive.auto.go)
      drive.model.laneLineProbs = [0.1, 0.1, 0.8, 0.8]
      drive.go(after)
      drive.points.append(point(-70, 3.4, 60))
      self.assertEqual(drive.go(0.2).auto.go, not stops)

  def test_a_lane_change_that_does_not_move(self):
    drive = Drive()
    drive.slow_over = 0.0
    self.assertStopped(drive.begin(9.3), 1)

  def test_a_lane_change_passes_the_line_without_alarm(self):
    drive = Drive()
    drive.points.append(point(-60, 3.4, 0))    # far enough behind, as fast as we are
    drive.points.append(point(70, 3.4, 5))
    watched = []
    drive.hint = True
    drive.go(16, lambda d: watched.append(d.auto.watch))
    self.assertEqual(drive.changes, 1)
    self.assertFalse(any(watched))

  def test_the_wheel_to_the_left_is_no_no(self):
    drive = Drive()
    drive.CS.steeringPressed, drive.CS.steeringTorque = True, 200
    self.assertStopped(drive.begin(15), 1)

  def test_an_error_ends_it_for_good(self):
    drive = Drive().begin(5.3)
    drive.auto.receive = mock.Mock(side_effect=ValueError)
    self.assertStopped(drive.go(1), 1)
    self.assertFalse(drive.auto.supported)

  def test_real_messages(self):
    drive = Drive()
    plan = messaging.new_message("longitudinalPlanSP")
    plan.longitudinalPlanSP.events = [{"name": ao.HINT}]
    drive.auto.hint = False
    drive.auto.take("longitudinalPlanSP", plan.as_reader().longitudinalPlanSP, 1.0)
    self.assertTrue(drive.auto.hint)
    for road, limit, want in (("中山高速公路", 110, True), ("福爾摩沙高速公路", 90, True), ("中山高速公路", 80, False), ("北安路二段", 110, False)):
      msg = messaging.new_message("liveMapDataSP")
      msg.liveMapDataSP.roadName, msg.liveMapDataSP.speedLimit, msg.liveMapDataSP.speedLimitValid = road, limit * KPH, True
      drive.auto.take("liveMapDataSP", msg.as_reader().liveMapDataSP, 1.0)
      self.assertEqual(drive.auto.motorway, want, (road, limit))
    msg = messaging.new_message("modelDataV2SP")
    msg.modelDataV2SP.overtakeSignal = True
    self.assertTrue(msg.as_reader().modelDataV2SP.overtakeSignal)
    msg.modelDataV2SP.overtakeStopped, msg.modelDataV2SP.overtakeWatch = False, True
    self.assertTrue(msg.as_reader().modelDataV2SP.overtakeWatch)
    self.assertFalse(msg.as_reader().modelDataV2SP.overtakeStopped)
    event = messaging.new_message("onroadEventsSP").onroadEventsSP
    event.events = [{"name": "overtakeStopped"}, {"name": "overtakeWatch"}]


if __name__ == "__main__":
  unittest.main()
