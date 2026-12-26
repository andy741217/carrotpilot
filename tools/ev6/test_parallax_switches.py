"""The sunnylink switches ParallaxAccelBoost and ParallaxAssistUndamped, through the real planner and controls code."""
import importlib.util
import sys
import unittest
from types import SimpleNamespace as Obj
from unittest import mock

import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

SOLVER = "openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.acados_ocp_solver_pyx"
if importlib.util.find_spec(SOLVER) is None:  # not built: the solver is mocked below anyway
  sys.modules[SOLVER] = mock.MagicMock()
lp = importlib.import_module("openpilot.selfdrive.controls.lib.longitudinal_planner")


class TestDefaults(unittest.TestCase):
  def test_defaults(self):
    self.assertFalse(Params().get_default_value("ParallaxAccelBoost"))
    self.assertTrue(Params().get_default_value("ParallaxAssistUndamped"))


class TestAccelBoost(unittest.TestCase):
  def request(self, head, switch, model_accel=0.5):
    """The e2e request of the planner after 3 s with a clear road, with the lead and the cruise speed out of the way."""
    model = log.Event.new_message().init("modelV2")
    model.parallaxHead = head
    model.action.desiredAcceleration = model_accel
    model.position.t, model.position.x = [0.0, 10.0], [0.0, 250.0]
    sm = {"modelV2": model, "carState": Obj(vEgo=20.0, vCruise=140.0, aEgo=0.0, standstill=False), "selfdriveState": Obj(personality=1, enabled=True),
          "controlsState": Obj(forceDecel=False, longControlState=log.ControlsState.new_message().longControlState.raw + 1),
          "vehicleParameters": Obj(roll=0.0), "radarState": None}
    planner = lp.LongitudinalPlanner.__new__(lp.LongitudinalPlanner)
    planner.CP = Obj(openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.5)
    planner.mpc = Obj(crash_cnt=0, source="lead0", set_weights=mock.Mock(), set_cur_state=mock.Mock(), update=mock.Mock(),
                      v_solution=np.full(13, 20.0), a_solution=np.full(13, 9.0), j_solution=np.zeros(12))
    planner.dt, planner.accel_boost, planner.curve_speed = 0.05, AccelBoost(), Obj(update=lambda *a: 0.0, reset=mock.Mock())
    planner.turn_speed = planner.arrival = Obj(update=lambda *a: None)
    planner.curve_slowdown = None
    planner.v_desired_filter = lp.FirstOrderFilter(20.0, 2.0, 0.05)
    planner.a_cruise, planner.output_a_target, planner.stop_hold = 0.0, 0.0, mock.Mock()
    planner.params, planner.parallax_boost, planner.params_read_t = Obj(get=lambda key, return_default: switch), False, -np.inf
    with mock.patch.object(lp.LongitudinalPlannerSP, "update"), \
         mock.patch.object(lp.LongitudinalPlannerSP, "update_targets", lambda self, sm, v, a, v_cruise: (v_cruise, a)), \
         mock.patch.object(lp, "get_accel_from_plan", return_value=9.0), mock.patch.object(lp, "get_cruise_accel", return_value=9.0):
      for _ in range(60):
        planner.update(sm)
    return planner.output_a_target

  def test_parallax_goes_out_as_it_is(self):
    self.assertAlmostEqual(self.request("V4.2.23", False), 0.5, places=5)
    self.assertAlmostEqual(self.request("V4.2.23", False, -0.8), -0.8, places=5)

  def test_the_switch_brings_the_boost_back(self):
    self.assertGreater(self.request("V4.2.23", True), 0.65)

  def test_the_stock_model_keeps_its_boost(self):
    self.assertAlmostEqual(self.request("", False), self.request("V4.2.23", True), places=5)
    self.assertGreater(self.request("", False), 0.65)


class TestUndamped(unittest.TestCase):
  def test_only_the_assist_of_parallax(self):
    def part(head, on, wanted=3e-4, own=1e-4):
      model = Obj(parallaxHead=head, action=Obj(desiredCurvature=wanted, headCurvature=own))
      return ControlsExt.get_undamped_curvature(Obj(parallax_assist_undamped=on), model)
    self.assertAlmostEqual(part("V4.2.23", True), 2e-4)
    self.assertEqual(part("V4.2.23", False), 0.0)
    self.assertEqual(part("", True, own=0.0), 0.0)  # the stock model does not fill headCurvature


if __name__ == "__main__":
  unittest.main()
