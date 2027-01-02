#!/usr/bin/env python3
import math
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.ev6_curve_limit import OFF, CurveSlowdown, TurnSlowdown, read_mode as curve_mode
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.park_search import ParkSearch
from openpilot.selfdrive.navigation.route import SLOW_BRAKE, Arrival, TurnSpeed
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.cross_traffic import CrossTraffic
from openpilot.sunnypilot.selfdrive.controls.lib.cut_in import CutIn
from openpilot.sunnypilot.selfdrive.controls.lib.junction_control import JunctionControl
from openpilot.sunnypilot.selfdrive.controls.lib.merge_speed import MergeSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.slow_reason import SlowReason

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
SPSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
SP_SOURCES = {SPSource.sccVision: "sccVision", SPSource.sccMap: "sccMap", SPSource.speedLimitAssist: "speedLimit"}
OWN_SOURCES = {LongitudinalPlanSource.cruise: "cruise", LongitudinalPlanSource.e2e: "model"}  # the others are leads
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.turn_speed = TurnSpeed()
    slow_in_curves = CP.carFingerprint == "KIA_EV6" and curve_mode() != OFF  # one switch for both speeds
    self.curve_slowdown = CurveSlowdown(dt) if slow_in_curves else None
    self.slowing_in_curve = False
    self.turn_slowdown = TurnSlowdown(dt) if slow_in_curves else None
    self.slowing_in_turn = False
    self.cut_in = CutIn(CP)
    self.merge_speed = MergeSpeed(CP)
    self.cross_traffic = CrossTraffic(CP)
    self.junction = JunctionControl(CP)
    self.arrival = Arrival()
    self.park_search = ParkSearch(self.dt)
    self.slow_reason = SlowReason()

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    cap, rules = None, {}  # who has lowered the set speed, and what our rules ask for: only for slow_reason
    v_turn = self.turn_speed.update(sm, time.monotonic())
    if v_turn is not None and v_turn < v_cruise:
      v_cruise, cap = v_turn, "navTurn"
      a_cruise_min = SLOW_BRAKE
    v_junction = self.junction.update(sm, self.events_sp, self.output_a_target, time.monotonic())
    if v_junction is not None and v_junction < v_cruise:
      v_cruise, cap = v_junction, "junction"
      a_cruise_min = SLOW_BRAKE
    v_arrival = self.arrival.update(sm, time.monotonic())
    if v_arrival is not None and v_arrival < v_cruise:
      v_cruise, cap = v_arrival, "arrival"
      a_cruise_min = SLOW_BRAKE
    v_park = self.park_search.update(sm, time.monotonic())
    if v_park is not None and v_park < v_cruise:
      v_cruise, cap = v_park, "parkSearch"
      a_cruise_min = SLOW_BRAKE
    if sm['controlsState'].forceDecel:
      v_cruise, cap = 0.0, "driverUnresponsive"
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      if self.curve_slowdown is not None:
        self.curve_slowdown.reset()
      self.cut_in.reset()
      self.merge_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)
    cap = SP_SOURCES.get(self.source, cap)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    base = [(a, OWN_SOURCES.get(source, "lead")) for a, source, _ in candidates]

    if self.curve_slowdown is not None and not reset_state:
      CS = sm['carState']
      most = self.curve_slowdown.update(sm['carOutput'].actuatorsOutput.torqueOutputCan, CS.steeringAngleDeg, sm['controlsState'].curvature, v_ego,
                                        sm['carControl'].latActive, CS.steeringPressed, a_prev)
      if (most is not None) != self.slowing_in_curve:
        self.slowing_in_curve = most is not None
        cloudlog.info(f"curve slowdown {'on' if self.slowing_in_curve else 'off'} at {v_ego * 3.6:.0f} km/h, {CS.steeringAngleDeg:.0f} deg")
      if most is not None:
        candidates.append((most, LongitudinalPlanSource.cruise, False))
        rules["curve"] = most

    if self.turn_slowdown is not None:  # also while the driver has the pedals, for the hint
      most = self.update_turn_slowdown(sm, v_ego, not reset_state and sm['carControl'].longActive, a_prev)
      if most is not None:
        candidates.append((most, LongitudinalPlanSource.cruise, False))
        rules["turn"] = most

    if not reset_state:
      most = self.cut_in.update(sm, a_prev, time.monotonic())
      if most is not None:  # it can only lower the acceleration
        candidates.append((most, LongitudinalPlanSource.cruise, False))
        rules["cutIn"] = most
      most = self.merge_speed.update(sm, a_prev, time.monotonic())
      if most is not None:  # the same
        candidates.append((most, LongitudinalPlanSource.cruise, False))
        rules["merge"] = most

    # also while the driver has the pedals, for the warning. It can only lower the acceleration
    most = self.cross_traffic.update(sm, self.events_sp, not reset_state and sm['carControl'].longActive, a_prev, time.monotonic())
    if most is not None:
      candidates.append((most[0], LongitudinalPlanSource.cruise, most[1]))
      rules["crossTraffic"] = most[0]

    if self.junction.most is not None and not reset_state:  # the same
      candidates.append((self.junction.most[0], LongitudinalPlanSource.cruise, self.junction.most[1]))
      rules["junctionWait"] = self.junction.most[0]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    self.slow_reason.update(base, rules, cap, {"crossTraffic": self.cross_traffic.why}, off=reset_state)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def update_turn_slowdown(self, sm, v_ego, can_brake, a_prev):
    CS, controls = sm['carState'], sm['controlsState']
    # curvature to degrees at the wheel, right positive to left positive. Slip is small below 40 km/h
    behind = -math.degrees((controls.desiredCurvature - controls.curvature) * self.CP.wheelbase * max(sm['vehicleParameters'].steerRatio, 0.1))
    sent = sm['carOutput'].actuatorsOutput.torqueOutputCan
    most = self.turn_slowdown.update(sent, CS.steeringAngleDeg, behind, v_ego, sm['carControl'].latActive, CS.steeringPressed, can_brake, a_prev)
    if self.turn_slowdown.hint and not CS.brakePressed:
      self.events_sp.add(custom.OnroadEventSP.EventName.turnEaseOff)
    if (most is not None) != self.slowing_in_turn or self.turn_slowdown.hint:
      self.slowing_in_turn = most is not None
      what = 'hint' if self.turn_slowdown.hint else 'on' if self.slowing_in_turn else 'off'
      cloudlog.info(f"turn slowdown {what} at {v_ego * 3.6:.0f} km/h, {CS.steeringAngleDeg:.0f} deg, {behind:.0f} behind, torque {sent:.0f}")
    return most

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)

    if self.junction.mode:
      junction = messaging.new_message('tJunction', valid=True)
      self.junction.fill(junction.tJunction)
      pm.send('tJunction', junction)
