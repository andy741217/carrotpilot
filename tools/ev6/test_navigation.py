"""Offline tests for following a route: slowing down, asking the model to turn, and the blinker as the go-ahead."""
import importlib.util
import sys
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

from openpilot.cereal import custom, log

ROOT = Path(__file__).resolve().parents[2] / "openpilot"


def load(name, path, **modules):
  stand_ins = {key: types.ModuleType(key) for key in modules}
  for key, values in modules.items():
    stand_ins[key].__dict__.update(values)
  spec = importlib.util.spec_from_file_location(name, ROOT / path)
  module = importlib.util.module_from_spec(spec)
  with mock.patch.dict(sys.modules, stand_ins):
    spec.loader.exec_module(module)
  return module


class Alc:
  lane_change_set_timer, auto_lane_change_allowed, lane_change_blocked = 0, False, False

  def __init__(self, dh=None):
    pass

  def update_params(self):
    pass

  def update_state(self):
    pass

  def update_lane_change(self, *args):
    pass


class NoLaneTurn(Alc):
  def update_lane_turn(self, **kwargs):
    pass

  def get_turn_direction(self):
    return custom.ModelDataV2SP.TurnDirection.none


route = load("nav_route", "selfdrive/navigation/route.py")
desire = load("nav_desire", "selfdrive/controls/lib/desire_helper.py", **{
  "openpilot.common.realtime": {"DT_MDL": 0.05},
  "openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change": {"AutoLaneChangeController": Alc, "AutoLaneChangeMode": Obj(OFF=-1)},
  "openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire": {"LaneTurnController": NoLaneTurn}})


class Sm(dict):
  def __init__(self, distance, kind="turn", modifier="left", assist="turn", v=8.0, steer=0.0, valid=True, angle=""):
    maneuvers = [Obj(type=assist, modifier=angle)] if assist is not None else []
    super().__init__(navInstruction=Obj(maneuverDistance=distance, maneuverType=kind, maneuverModifier=modifier, allManeuvers=maneuvers),
                     carState=Obj(vEgo=v, steeringAngleDeg=steer))
    self.seen = self.alive = {"navInstruction": True}
    self.valid = {"navInstruction": valid}
    self.logMonoTime = {"navInstruction": int(100e9)}


class TestRoute(unittest.TestCase):
  def ask(self, now=100.0, stopping=False, **kwargs):
    sm = Sm(**({"distance": 20.0} | kwargs))
    turn = route.next_turn(sm, now)
    return route.requested_turn(turn, sm["carState"].vEgo, stopping), route.approach_speed(turn)

  def test_only_what_the_driver_chose(self):
    self.assertEqual(self.ask(), ("left", route.TURN_SPEED["left"]))
    self.assertEqual(self.ask(assist="slow"), (None, route.TURN_SPEED["left"]))
    for assist in (None, "", "else"):
      self.assertEqual(self.ask(assist=assist), (None, None))

  def test_nothing_without_a_current_route(self):
    self.assertEqual(self.ask(valid=False), (None, None))
    self.assertEqual(self.ask(now=103.0), (None, None))
    self.assertIsNone(route.TurnSpeed().update({}, 100.0))  # the maneuver tests feed the planner a plain dict

  def test_kinds(self):
    self.assertEqual(self.ask(modifier="sharp right")[0], "right")
    for kind, modifier in (("turn", "straight"), ("turn", "slight left"), ("turn", "uturn"), ("fork", "left"), ("off ramp", "right"), ("arrive", "left"), ("", "")):
      self.assertEqual(self.ask(kind=kind, modifier=modifier), (None, None), kind)
    self.assertEqual(self.ask(kind="roundabout", modifier="right"), (None, route.ROUNDABOUT_SPEED))

  def test_window(self):
    self.assertEqual(self.ask(distance=39.0)[0], "left")
    self.assertIsNone(self.ask(distance=41.0)[0])
    self.assertEqual(self.ask(distance=45.0, now=101.0)[0], "left")  # we drove on since the message
    self.assertIsNone(self.ask(distance=-11.0)[0])
    self.assertIsNone(self.ask(v=0.5)[0])
    self.assertIsNone(self.ask(stopping=True)[0])

  def test_speed_goes_with_the_corner(self):
    speeds = [self.ask(angle=a)[1] for a in ("30", "57", "90", "120", "180")]
    self.assertEqual(speeds, sorted(speeds, reverse=True))
    self.assertAlmostEqual(speeds[2], route.TURN_SPEED["left"], places=2)
    self.assertAlmostEqual(speeds[1] * 3.6, 30.8, delta=0.5)
    self.assertEqual((speeds[0], speeds[4]), (10.0, 4.5))

  def test_corner_angle(self):
    meter = 1 / 111319.49
    line = lambda *points: np.array([121.0, 0.0]) + np.array(points) * meter
    self.assertAlmostEqual(route.corner_angle(line((-100, 0), (0, 0)), line((0, 0), (0, 80))), 90, delta=0.1)
    self.assertAlmostEqual(route.corner_angle(line((-100, 0), (-2, 0), (0, 0), (0, 0)), line((0, 0), (5, 0), (50, -45))), 34, delta=12)
    self.assertEqual(route.corner_angle(line((0, 0), (0, 0)), line((0, 0), (0, 0))), 0)

  def test_no_braking_once_the_wheel_is_turned(self):
    self.assertEqual(route.TurnSpeed().update(Sm(5.0, v=9.0, steer=40.0), 100.0), 9.0)
    self.assertEqual(route.TurnSpeed().update(Sm(5.0, v=9.0, steer=5.0), 100.0), route.TURN_SPEED["left"])

  def test_speed_is_kept_through_the_turn(self):
    speed = route.TurnSpeed()
    self.assertGreater(speed.update(Sm(100.0), 100.0), 10.0)
    slow = speed.update(Sm(5.0), 100.0)
    self.assertEqual(speed.update(Sm(400.0, steer=200.0, v=5.0), 100.5), slow)   # navd is at the next one already
    self.assertGreater(speed.update(Sm(400.0, steer=10.0), 101.0), 20.0)
    speed.update(Sm(5.0), 100.0)
    self.assertIsNone(speed.update(Sm(400.0, steer=200.0, assist=None), 100.5))


class TestArrival(unittest.TestCase):
  def setUp(self):
    self.arrival = route.Arrival()

  def drive(self, distance, v=6.0, left=False, right=False, gas=False, enabled=True, cruise=50.0, **kwargs):
    sm = Sm(distance, **({"kind": "arrive", "modifier": "right", "assist": "slow", "v": v} | kwargs))
    sm["carState"].__dict__.update(leftBlinker=left, rightBlinker=right, gasPressed=gas, vCruise=cruise)
    sm["selfdriveState"] = Obj(enabled=enabled)
    return self.arrival.update(sm, 100.0)

  def test_slows_but_never_stops_by_itself(self):
    speeds = [self.drive(d, v=v) for d, v in ((250, 13.9), (130, 13.9), (60, 9.0), (20, 5.6), (0, 5.6), (-25, 5.6))]
    self.assertGreater(speeds[0], 13.9)
    self.assertEqual(speeds, sorted(speeds, reverse=True))
    self.assertEqual(speeds[-1], route.ARRIVE_SPEED[0])
    self.assertIsNone(self.drive(-31))
    self.assertEqual(self.drive(10, cruise=100.0), route.ARRIVE_SPEED[1])

  def test_only_when_the_driver_chose_it(self):
    for assist in (None, ""):
      self.assertIsNone(self.drive(20, assist=assist))
      self.assertIsNone(self.drive(20, assist=assist, right=True))
    self.assertIsNone(self.drive(20, kind="turn", right=True))

  def test_right_blinker_stops_and_holds(self):
    self.drive(50)
    self.assertEqual(self.drive(40, right=True), 0.0)
    self.assertEqual(self.drive(30), 0.0)                     # the blinker went off by itself
    self.assertEqual(self.drive(25, v=0.0, valid=False), 0.0)  # the phone ended the trip: the car must not drive off
    self.assertEqual(self.drive(25, v=0.0, kind="turn"), 0.0)
    self.assertIsNone(self.drive(25, v=0.0, gas=True))
    self.assertIsNone(self.drive(20))                          # not again for this destination
    self.assertIsNone(self.drive(15, right=True))
    self.drive(500)
    self.assertIsNotNone(self.drive(100))                      # another one

  def test_blinker_that_means_something_else(self):
    self.assertGreater(self.drive(50, right=True), 0.0)        # still on from the last turn
    self.assertGreater(self.drive(40, right=True, left=True), 0.0)
    self.assertGreater(self.drive(40), 0.0)
    self.assertGreater(self.drive(40, left=True), 0.0)
    self.assertGreater(self.drive(100, right=True), 0.0)       # too early
    self.assertGreater(self.drive(40, v=11.0, right=True), 0.0)  # a lane change
    self.assertGreater(self.drive(40, v=0.0, right=True), 0.0)

  def test_taking_over(self):
    for how in ({"gas": True}, {"left": True}, {"enabled": False}):
      self.setUp()
      self.drive(50)
      self.drive(40, right=True)
      self.assertIsNone(self.drive(35, **how), how)
    self.assertGreater(self.drive(30), 0.0)

  def test_accelerator_before_it_slows(self):
    self.drive(280, v=10.0, gas=True)
    self.assertIsNotNone(self.drive(100, v=10.0))


class TestDesire(unittest.TestCase):
  def setUp(self):
    self.dh = desire.DesireHelper()

  def step(self, nav_turn, blinker, v=5.0, active=True, frames=1, own=None, **blind):
    for _ in range(frames):
      self.dh.update(Obj(vEgo=v, leftBlinker="l" in blinker, rightBlinker="r" in blinker, steeringPressed=False, steeringTorque=0.0, brakePressed=False,
                         leftBlindspot=blind.get("left", False), rightBlindspot=blind.get("right", False)), active, 0.0, nav_turn=nav_turn, route_signal=own)
    return self.dh.desire

  def test_the_blinker_is_the_go_ahead(self):
    self.step(None, "", frames=200)
    self.assertEqual(self.step("left", ""), log.Desire.none)
    self.assertEqual(self.step("left", "r"), log.Desire.none)
    self.assertEqual(self.step("left", "lr"), log.Desire.none)
    self.assertEqual(self.step("left", "l"), log.Desire.turnLeft)
    self.assertEqual(self.step("right", "r"), log.Desire.turnRight)

  def test_our_own_signal_is_the_go_ahead_for_the_turn(self):
    self.assertEqual(self.step("left", "", own="left"), log.Desire.turnLeft)
    self.assertEqual(self.step(None, "", own="left", frames=40), log.Desire.turnLeft)  # on through the turn
    self.assertEqual(self.step(None, ""), log.Desire.none)
    self.assertEqual(self.step("right", "", own="right"), log.Desire.turnRight)

  def test_our_own_signal_does_nothing_else(self):
    for case in ({"nav_turn": None}, {"nav_turn": "right"}, {"active": False}, {"v": 11.5}, {"left": True}, {"blinker": "r"}, {"blinker": "lr"}):
      self.setUp()
      self.assertEqual(self.step(**({"nav_turn": "left", "blinker": "", "own": "left", "frames": 60} | case)), log.Desire.none, case)
      self.assertEqual(self.dh.lane_change_state, log.LaneChangeState.off, case)
    for v in (9.5, 20.0):  # and never a lane change
      self.setUp()
      self.step(None, "", v=v)
      self.step(None, "", v=v, own="left", frames=100)
      self.assertEqual(self.dh.lane_change_state, log.LaneChangeState.off)

  def test_a_blinker_alone_does_nothing(self):
    self.assertEqual(self.step(None, "l", frames=50), log.Desire.none)

  def test_blocked(self):
    self.assertEqual(self.step("left", "l", left=True), log.Desire.none)
    self.assertEqual(self.step("left", "l", active=False), log.Desire.none)
    self.assertEqual(self.step("left", "l", v=11.2), log.Desire.none)
    self.assertEqual(self.step("left", "l", v=11.0), log.Desire.turnLeft)

  def test_goes_on_while_the_route_moves_to_the_next_step(self):
    self.step("left", "l")
    self.assertEqual(self.step(None, "l", frames=40), log.Desire.turnLeft)
    self.assertEqual(self.step(None, "", frames=1), log.Desire.none)
    self.assertEqual(self.step(None, "l", frames=1), log.Desire.none)
    self.step("left", "l")
    self.assertEqual(self.step(None, "l", frames=90), log.Desire.none)


class Values:
  """LaneTurnDesire on, at 25 mph"""
  value = 25.0

  def get_bool(self, key):
    return True

  def get(self, key, return_default=False):
    return self.value


turning = load("lane_turn", "sunnypilot/selfdrive/controls/lib/lane_turn_desire.py", **{"openpilot.common.params": {"Params": Values}})


class TestBlinkerSpeeds(unittest.TestCase):
  """Below 40 km/h the driver's blinker means a turn, from 50 km/h on a lane change, in between only a light."""
  def setUp(self):
    self.dh = desire.DesireHelper()
    self.dh.lane_turn_controller = turning.LaneTurnController(self.dh)
    self.dh.alc.auto_lane_change_allowed = True

  def step(self, kph, blinker, frames=20, prob=1.0):
    for _ in range(frames):
      self.dh.update(Obj(vEgo=kph / 3.6, leftBlinker=blinker == "l", rightBlinker=blinker == "r", steeringPressed=False, steeringTorque=0.0, brakePressed=False,
                         leftBlindspot=False, rightBlindspot=False), True, prob)
    return self.dh.desire

  def test_speeds(self):
    for blinker, turn, change in (("l", log.Desire.turnLeft, log.Desire.laneChangeLeft), ("r", log.Desire.turnRight, log.Desire.laneChangeRight)):
      for kph, expected in ((5, turn), (25, turn), (33, turn), (39.9, turn), (40.1, log.Desire.none), (45, log.Desire.none), (49.9, log.Desire.none),
                            (50.1, change), (90, change)):
        self.setUp()
        self.step(kph, "")
        self.assertEqual(self.step(kph, blinker), expected, (kph, blinker))

  def test_slowing_down_with_the_blinker_on(self):
    self.dh.alc.auto_lane_change_allowed = False  # waits for a nudge
    self.step(60, "")
    self.assertEqual([self.step(v, "l") for v in (60, 45, 39, 25)], [log.Desire.none] * 2 + [log.Desire.turnLeft] * 2)

  def test_speeding_up_with_the_blinker_on(self):
    self.assertEqual([self.step(v, "l") for v in (30, 45, 55, 70)], [log.Desire.turnLeft] + [log.Desire.none] * 3)

  def test_braking_during_a_lane_change(self):
    self.step(55, "")
    self.assertEqual([self.step(v, "l") for v in (55, 45, 35)], [log.Desire.laneChangeLeft] * 3)
    self.assertEqual(self.step(35, "l", prob=0.0), log.Desire.turnLeft)  # it is over, the blinker still on

  def test_value_is_limited(self):
    with mock.patch.object(Values, "value", 60.0):
      self.setUp()
      self.assertEqual(self.step(41, "l"), log.Desire.none)
    with mock.patch.object(Values, "value", 16.0):
      self.setUp()
      self.assertEqual([self.step(v, "l") for v in (30, 25)], [log.Desire.none, log.Desire.turnLeft])


class TestSteps(unittest.TestCase):
  """The car cuts a corner of a line with few points, as Mapbox sends them, 200 m before and after it."""
  def test_next_step_after_a_turn(self):
    names = ("openpilot.cereal.messaging", "openpilot.common.api", "openpilot.common.params", "openpilot.common.realtime", "openpilot.common.swaglog")
    navd = load("nav_navd", "selfdrive/navigation/navd.py", **{name: {"API_HOST": "", "Api": None, "Params": None, "Ratekeeper": None, "cloudlog": None}
                                                               for name in names})
    meter = np.array([1 / (111319.49 * np.cos(np.radians(25))), 1 / 111319.49])
    place = lambda *points: (np.array([121.0, 25.0]) + np.array(points) * meter).tolist()
    engine = navd.RouteEngine.__new__(navd.RouteEngine)
    engine.set_route([{"distance": 200.0, "geometry": {"coordinates": place((0, -200), (0, 0))}}, {"distance": 200.0, "geometry": {"coordinates": place((0, 0), (-200, 0))}}])

    def done(x, y):
      engine.last_position = place((x, y))[0]
      along, off = route.along_path(engine.route_geometry[0], engine.last_position)
      return engine.on_next_step(200.0 - along, off)
    self.assertEqual([done(*p) for p in ((1, -100), (1, -20), (1, -9), (-3, -5), (-9, -2), (-25, 1))], [False] * 4 + [True] * 2)


if __name__ == "__main__":
  unittest.main()
