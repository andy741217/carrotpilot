#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.hyundai.values import is_canfd_escc, is_ev6_without_escc
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.car.radar_points import CutInHold, with_points
from openpilot.selfdrive.car.nav_signal import NavSignal, Settings, cluster_nav
from openpilot.selfdrive.car.park_steer import ParkSteer
from openpilot.selfdrive.car.moving import MOVING, Movers, ground_speed, turn_rate

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.system.manager.ev6_research.radar_interface import (
  CornerClusterSmoother, RearClusterSmoother, SideLaneTracker, bcw_flags_from_frame,
  nominal_cluster_points, parser_rear_cluster_points, read_rear_cluster,
)
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'modelV2', 'customReservedRawData0', 'navInstruction'] +
                                  ['carControlSP', 'longitudinalPlanSP', 'modelDataV2SP', 'parkSearch'])
    self.ev6_rear_cluster_points = (0.0, ())  # (monotonic stamp, BCW-confirmed rear-scan points)
    self.ev6_rear_cluster_smoother = RearClusterSmoother()
    self.ev6_corner_cluster_smoother = CornerClusterSmoother()
    self.ev6_side_lane_tracker = SideLaneTracker()
    self.ev6_other_radar_points = ()
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP', 'customReservedRawData1',
                                                                                                    'customReservedRawData2'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    # With the ESCC the panda gives the E-CAN its number 0 only with the car's safety mode. carState can't be valid before, and selfdrived would
    # wait for it until its timeout. There is no ECU to silence first on this car, so the safety mode need not wait for controls_update.
    if is_canfd_escc(self.CP):
      cloudlog.warning("ESCC found: E-CAN is bus 0 from now on")
      self.params.put_bool("ControlsReady", True, block=True)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    self.nav_signal = NavSignal(self.CP, cloudlog.warning)
    self.nav_signal_settings = Settings(self.nav_signal, self.params)
    self.park_steer = ParkSteer(self.CP, cloudlog.warning)
    self.lane_change_enabled = True

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    CS_SP = convert_to_capnp(CS_SP)
    self.nav_signal.observe(can_list, CS, time.monotonic())
    self.park_steer.observe(can_list, time.monotonic())

    # BCW flags straight from CAN for the nominal cluster entry, so the
    # ev6_xy payload is no longer required for the cluster track.
    if self.CP.carFingerprint == "KIA_EV6":
      try:
        now = time.monotonic()
        bcw_bus = 1 if is_ev6_without_escc(self.CP) else 0
        stamps = getattr(self, "ev6_bcw_stamps", None)
        if stamps is None:
          stamps = self.ev6_bcw_stamps = {}
        for _, frames in can_list:
          for address, dat, src in frames:
            flags = bcw_flags_from_frame(src - bcw_bus, address, dat)
            if flags is not None:
              for side, active in zip(("L", "R"), flags):
                if active:
                  stamps[side] = now
                else:
                  stamps.pop(side, None)
      except Exception:
        pass

    # Update radar tracks from CAN
    self.RI.ego_stopped = CS.vEgo < 2.0  # rear objects are shown without BCW when (nearly) stopped
    RD: structs.RadarDataT | None = self.RI.update(can_list)
    if self.CP.carFingerprint == "KIA_EV6" and RD is not None:
      # Native opendbc rear-scan parser points (trackId 2000/2001,
      # corner430 label) are the primary rear-track source; strip them
      # from RD so the fused side-lane point is the single published
      # track (no double injection). Payload path is fallback only.
      try:
        parser_points = parser_rear_cluster_points(tuple(RD.points))
        if parser_points:
          self.ev6_parser_rear_seen_t = time.monotonic()
          RD = with_points(RD,
                           [p for p in RD.points if not (str(p.radarSource) == "corner430" and p.trackId in (2000, 2001))],
                           [p for p in RD.displayPoints if not (str(p.radarSource) == "corner430" and p.trackId in (2000, 2001))])
        self.ev6_parser_rear_points = parser_points
      except Exception:
        self.ev6_parser_rear_points = ()
      # Corner objects get the same XY + relative-velocity continuous
      # motion as the rear-scan icon: passing vehicles glide forward,
      # overtaken vehicles glide backward through the side to the rear
      # quadrant instead of vanishing alongside.
      corner_smoother = getattr(self, "ev6_corner_cluster_smoother", None)
      if corner_smoother is None:
        corner_smoother = self.ev6_corner_cluster_smoother = CornerClusterSmoother()
      try:
        if RD.errors.canError:
          corner_smoother.clear()
          beside_smoother = getattr(self, "ev6_beside_cluster_smoother", None)
          if beside_smoother is not None:
            beside_smoother.clear()
          tracker = getattr(self, "ev6_side_lane_tracker", None)
          if tracker is not None:
            tracker.clear()
          self.ev6_other_radar_points = ()
        else:
          now = time.monotonic()
          corner_smoother.update(tuple(RD.points), now)
          # The object lists follow a car from behind us until it is ahead, they are for the cluster only
          beside_smoother = getattr(self, "ev6_beside_cluster_smoother", None)
          if beside_smoother is None:
            beside_smoother = self.ev6_beside_cluster_smoother = CornerClusterSmoother()
          movers = getattr(self, "ev6_corner_movers", None)
          if movers is None:
            movers = self.ev6_corner_movers = Movers()
          turn = turn_rate(CS.vEgo, CS.steeringAngleDeg)
          movers.update([((str(p.radarSource), int(p.trackId)), ground_speed(p.vRel, p.yRel, CS.vEgo, turn)) for p in RD.displayPoints
                         if str(p.radarSource).startswith("corner")], CS.vEgo, now)
          # Only the next lane, and nobody who comes towards us
          beside_smoother.update(tuple(p for p in RD.displayPoints if str(p.radarSource) == "corner430" and abs(p.yRel) < 4.8 and p.dRel > -60.0 and
                                       ground_speed(p.vRel, p.yRel, CS.vEgo, turn) > -MOVING), now)
          self.ev6_other_radar_points = tuple(
            p for p in RD.points if str(p.radarSource) not in ("corner180", "corner235", "corner430"))
      except Exception:
        corner_smoother.clear()
        self.ev6_other_radar_points = ()

    self.sm.update(0)

    # Payload fallback only while the native parser has produced no rear
    # track recently (old opendbc / parser absent). ev6_xy remains for
    # debug/research boxes either way.
    parser_fresh = time.monotonic() - getattr(self, "ev6_parser_rear_seen_t", 0.0) < 1.0
    if self.CP.carFingerprint == "KIA_EV6" and not parser_fresh and self.sm.updated['customReservedRawData0']:
      try:
        now = time.monotonic()
        smoother = getattr(self, "ev6_rear_cluster_smoother", None)
        if smoother is None:
          smoother = self.ev6_rear_cluster_smoother = RearClusterSmoother()
        self.ev6_rear_cluster_points = (now, read_rear_cluster(self.sm['customReservedRawData0'], smoother, now))
      except Exception:
        self.ev6_rear_cluster_points = (0.0, ())
        self.ev6_rear_cluster_smoother = RearClusterSmoother()

    # Extrapolate every cluster icon by its relative velocity each loop
    # so adjacent vehicles glide continuously (forward when passing ego,
    # backward when ego overtakes them) instead of jumping stepwise.
    if self.CP.carFingerprint == "KIA_EV6":
      now = time.monotonic()
      smoother = getattr(self, "ev6_rear_cluster_smoother", None)
      if smoother is None:
        smoother = self.ev6_rear_cluster_smoother = RearClusterSmoother()
      # Parser measurements + BCW nominal entry (sides without a track).
      # Nominal is display-only and never injected into radarTracks.
      if RD is not None and not RD.errors.canError:
        try:
          parser_points = getattr(self, "ev6_parser_rear_points", ())
          stamps = getattr(self, "ev6_bcw_stamps", {})
          bcw_sides = {side: side in stamps and now - stamps[side] < 0.15 for side in ("L", "R")}
          nominal = nominal_cluster_points(bcw_sides, {p.trackId for p in parser_points}) \
            if parser_points or parser_fresh else ()
          if parser_points or nominal:
            smoother.update(parser_points + nominal, now)
        except Exception:
          pass
      rear_points = smoother.output(now)
      self.ev6_rear_cluster_points = (now, rear_points)
      corner_smoother = getattr(self, "ev6_corner_cluster_smoother", None)
      corner_points = corner_smoother.output(now) if corner_smoother is not None else ()
      # Fuse rear-scan + corner measurements into one adjacent-lane track
      # per side (trajectory + driving state: approaching / passing /
      # alongside / falling_behind / leaving). The fused point replaces
      # the separate rear + absorbed corner points for the OEM cluster;
      # other corner objects remain ordinary points.
      tracker = getattr(self, "ev6_side_lane_tracker", None)
      if tracker is None:
        tracker = self.ev6_side_lane_tracker = SideLaneTracker()
      try:
        fused_points, fused_radar_points, consumed = tracker.update(rear_points, corner_points, now)
        self.ev6_side_lane_tracks = tracker.snapshot(now)
        self.CI.CS.ev6_side_lane_tracks = self.ev6_side_lane_tracks
      except Exception:
        tracker.clear()
        fused_points, fused_radar_points, consumed = rear_points, (), set()
      # The cluster gets only vehicles that have been seen driving, otherwise a row of parked cars slides past all the
      # time. It has a side lane tracker of its own: the fused points above also go to radarTracks and stay as they are.
      cluster_tracker = getattr(self, "ev6_cluster_side_lane_tracker", None)
      if cluster_tracker is None:
        cluster_tracker = self.ev6_cluster_side_lane_tracker = SideLaneTracker()
      try:
        movers = getattr(self, "ev6_corner_movers", None)
        driving = tuple(p for p in corner_points if movers is not None and (str(p.radarSource), int(p.trackId)) in movers.known)
        beside_smoother = getattr(self, "ev6_beside_cluster_smoother", None)
        beside = tuple(p for p in beside_smoother.output(now) if (str(p.radarSource), int(p.trackId)) in movers.known) if beside_smoother is not None else ()
        # They know these cars best: no second icon from the other corner radars or the blind spot warning
        driving = beside + tuple(p for p in driving if not any(abs(p.dRel - q.dRel) < 5.0 and abs(p.yRel - q.yRel) < 1.7 for q in beside))
        rear = tuple(p for p in rear_points if not any(p.yRel * q.yRel > 0 for q in beside))
        cluster_fused, _, used = cluster_tracker.update(rear, driving, now)
      except Exception:
        cluster_tracker.clear()
        driving, cluster_fused, used = (), rear_points, set()
      points = getattr(self, "ev6_other_radar_points", ()) + tuple(p for p in driving if id(p) not in used) + cluster_fused
      # A car that cuts in stays beside us in the cluster until it is shown as the car ahead
      cut_in = getattr(self, "ev6_cut_in_hold", None)
      if cut_in is None:
        cut_in = self.ev6_cut_in_hold = CutInHold()
      try:
        if RD is not None:
          self.ev6_cut_in_raw = () if RD.errors.canError else tuple(RD.displayPoints)
        lead = self.sm['carControlSP'].leadOne
        points = cut_in.update(points, getattr(self, "ev6_cut_in_raw", ()), float(lead.dRel) if lead.status else None, now)
      except Exception:
        cut_in.clear()
      self.CI.CS.ev6_cluster_radar_snapshot = (now, points)

      # Publish the fused side-lane track (only when a real rear-scan
      # measurement contributes; never the BCW nominal point, never a
      # corner-only track already in radarTracks) so the C4 UI shows one
      # continuous adjacent-lane trajectory. radard ignores dRel < 0
      # points, so rear tracks cannot become a lead; a passing vehicle
      # entering the front quadrant is an adjacent-lane point like the
      # existing corner objects.
      if RD is not None and not RD.errors.canError:
        try:
          injected = []
          for point in fused_radar_points:
            pt = structs.RadarData.RadarPoint()
            pt.trackId = point.trackId
            pt.dRel = point.dRel
            pt.yRel = point.yRel
            pt.vRel = point.vRel
            pt.yvRel = getattr(point, "yvRel", 0.0)
            pt.measured = True
            # Existing enum value only: adding a rearScan RadarSource to
            # car.capnp aborted on-device capnp rebuild/manager startup.
            pt.radarSource = "corner430"
            injected.append(pt)
          if injected:
            RD = with_points(RD, list(RD.points) + injected, list(RD.displayPoints) + injected)
        except Exception:
          pass

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    if self.nav_signal.supported and self.sm.frame % 10 == 0:
      self.pm.send('customReservedRawData1', self.nav_signal.message())
      if (state := self.nav_signal.state(time.monotonic())) is not None:
        self.pm.send('customReservedRawData2', state)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      if self.CP.carFingerprint == "KIA_EV6":
        self.CI.CS.modelV2 = self.sm['modelV2'] if self.sm.valid['modelV2'] and self.sm.alive['modelV2'] else None
        if self.sm.frame % 5 == 0:
          self.CI.CS.cluster_nav = cluster_nav(self.sm, CS.vCruise * CV.KPH_TO_MS, CS.vEgo)
          self.CI.CS.lane_change_enabled = self.lane_change_enabled
      self.last_actuators_output, can_sends = self.CI.apply(CC, CC_SP, now_nanos)
      self.nav_signal.overtake = (self.sm.alive['modelDataV2SP'] and self.sm.valid['modelDataV2SP'] and
                                  self.sm['modelDataV2SP'].overtakeSignal)
      can_sends = [*can_sends, *self.nav_signal.update(CS, CC, self.sm, time.monotonic())]
      if self.sm.updated['parkSearch']:
        order = self.sm['parkSearch']
        self.park_steer.follow(order.session, order.angle if order.steer else None, time.monotonic())
      can_sends += self.park_steer.update(CS, CC, self.nav_signal.sending is not None, time.monotonic())
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()
      self.nav_signal_settings.update()
      self.park_steer.files()
      self.lane_change_enabled = self.params.get("AutoLaneChangeTimer", return_default=True) != AutoLaneChangeMode.OFF

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
