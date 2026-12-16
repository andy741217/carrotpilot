#!/usr/bin/env python3
"""Minimal live EV6 HUD / cluster runner for sunnypilot.

Ports the carrot-wip EV6 HUD rendering stack (park/reverse screens, EV6 model,
radar/corner-radar scene drawing) and feeds it from sunnypilot's standard cereal
services. Run on a device/desktop with raylib installed:

  python -m openpilot.selfdrive.carrot.cluster.ev6_hud_live --output window --width 1920 --height 480
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

CLUSTER_DIR = Path(__file__).resolve().parent
if str(CLUSTER_DIR) not in sys.path:
  sys.path.insert(0, str(CLUSTER_DIR))

from cluster_config import (  # noqa: E402
  BLUE, CLUSTER_HUD_PARAM, CLUSTER_PANEL_LAYOUT_DRIVING_LEFT, CLUSTER_RADAR_DISPLAY_PARAM,
  CLUSTER_RADAR_INFO_PARAM, CLUSTER_RADAR_SOURCE_COLOR_PARAM, CLUSTER_THEME_PARAM,
  DEFAULT_LANE_WIDTH_M, normalize_cluster_radar_display_mode, normalize_cluster_radar_info_mode,
  normalize_cluster_radar_source_color_mode, normalize_cluster_theme_mode,
)
from cluster_models import (  # noqa: E402
  ClusterAlert, ClusterUiState, DetectedVehicle, LaneMarking, ModelPathPoint, RadarPoint, TpmsInfo,
)
from cluster_renderer import ClusterUiRenderer  # noqa: E402
from cluster_vehicle_models import ego_model_name  # noqa: E402

try:
  from openpilot.common.params import Params
except Exception:
  Params = None


def _param_int(params, key, default=0):
  try:
    return int(params.get_int(key))
  except Exception:
    try:
      return int(params.get(key, return_default=True) or default)
    except Exception:
      return default


def standby_state() -> ClusterUiState:
  return ClusterUiState(
    speed_kph=0.0, accel_mps2=0.0, steering=0.0, speed_limit_kph=None, speed_limit_source=None,
    cruise_kph=None, cruise_display_state="off", gear_text=None, cruise_gap=None, lfa_active=None,
    left_signal=False, right_signal=False, left_blindspot=False, right_blindspot=False,
    lane_change=None, lane_change_phase="idle", lane_change_progress=0.0, highlight_lane=None,
    highlight_lane_offset=None, ego_lane_offset=0.0, road_view_lane_position=0.0,
    camera_lane_center_offset_m=None, lane_width_m=DEFAULT_LANE_WIDTH_M, steering_angle_deg=None,
    surround_yaw_deg=0.0, surround_pitch_deg=0.0, surround_view_active=False,
    lanes=(LaneMarking(-0.5, BLUE, "solid", width=7), LaneMarking(0.5, BLUE, "solid", width=7)),
  )


def _gear_text(gear) -> str | None:
  name = str(gear).lower()
  if "park" in name:
    return "P"
  if "reverse" in name:
    return "R"
  if "neutral" in name:
    return "N"
  if "drive" in name:
    return "D"
  if "sport" in name:
    return "S"
  if "low" in name:
    return "L"
  return None


def _radar_points(radar_tracks) -> tuple[RadarPoint, ...]:
  if radar_tracks is None:
    return ()
  pts = []
  for p in getattr(radar_tracks, "points", ()):
    source = str(getattr(p, "radarSource", "frontRadar"))
    if source in ("corner180", "corner235", "corner430"):
      source = "cornerRadar"
    elif source == "scc":
      source = "scc"
    else:
      source = "radarPoint"
    try:
      pts.append(RadarPoint(
        label="", longitudinal_m=float(p.dRel), lateral_m=float(p.yRel), source=source,
        relative_speed_mps=float(p.vRel), lateral_speed_mps=float(getattr(p, "yvRel", 0.0) or 0.0),
        relative_accel_mps2=float(getattr(p, "aRel", float("nan")) or 0.0),
      ))
    except Exception:
      continue
  return tuple(pts)


def build_state(sm, params=None) -> ClusterUiState:
  params = params or (Params() if Params is not None else None)
  base = standby_state()
  def _msg(name):
    try:
      return sm[name]
    except Exception:
      return None

  cs = _msg("carState")
  if cs is None:
    return base
  cp = _msg("carParams")
  fp = str(getattr(cp, "carFingerprint", "") or "KIA_EV6") if cp is not None else "KIA_EV6"
  onroad = False
  if params is not None:
    try:
      onroad = bool(params.get_bool("IsOnroad"))
    except Exception:
      onroad = False
  model = _msg("modelV2")
  radar_state = _msg("radarState")
  radar_tracks = _msg("radarTracks")
  cc = _msg("carControl")
  ss = _msg("selfdriveState")

  path = []
  lanes = base.lanes
  try:
    pos = model.position
    for x, y in zip(pos.x, pos.y):
      if math.isfinite(x) and math.isfinite(y) and 0.0 <= x <= 220.0:
        path.append(ModelPathPoint(forward_m=float(x), lateral_m=float(y)))
  except Exception:
    path = []
  try:
    if len(model.laneLines) >= 3:
      left_y = float(model.laneLines[1].y[0])
      right_y = float(model.laneLines[2].y[0])
      lanes = (LaneMarking(left_y, BLUE, "solid", width=7), LaneMarking(right_y, BLUE, "solid", width=7))
  except Exception:
    pass

  vehicles = []
  if radar_state is not None:
    for key, label in (("leadOne", "L1"), ("leadTwo", "L2")):
      lead = getattr(radar_state, key, None)
      if lead is not None and bool(getattr(lead, "present", False)):
        try:
          vehicles.append(DetectedVehicle(
            label=label, longitudinal_m=float(lead.dRel), lateral_m=float(lead.yRel), source="radarState",
            primary=True, relative_speed_mps=float(lead.vRel),
            radar_track_id=int(getattr(lead, "radarTrackId", 0) or 0),
          ))
        except Exception:
          pass

  gear = _gear_text(getattr(cs, "gearShifter", ""))
  speed_ms = float(getattr(cs, "vEgo", 0.0) or 0.0)
  cruise = getattr(cs, "cruiseState", None)
  cruise_enabled = bool(getattr(cruise, "enabled", False))
  cruise_available = bool(getattr(cruise, "available", False))
  cruise_display = "engaged" if cruise_enabled else ("paused" if cruise_available else "off")
  alert = None
  if ss is not None:
    t1 = str(getattr(ss, "alertText1", "") or "")
    t2 = str(getattr(ss, "alertText2", "") or "")
    if t1:
      alert = ClusterAlert(text1=t1, text2=t2, size=40, status=0)

  tpms_msg = getattr(cs, "tpms", None)
  tpms = TpmsInfo(
    fl=getattr(tpms_msg, "fl", None), fr=getattr(tpms_msg, "fr", None),
    rl=getattr(tpms_msg, "rl", None), rr=getattr(tpms_msg, "rr", None),
  ) if tpms_msg is not None else TpmsInfo()

  radar_info_mode = _param_int(params, CLUSTER_RADAR_INFO_PARAM, 4)
  radar_display_mode = _param_int(params, CLUSTER_RADAR_DISPLAY_PARAM, 0)
  source_color_mode = _param_int(params, CLUSTER_RADAR_SOURCE_COLOR_PARAM, 0)
  from dataclasses import replace
  return replace(
    base,
    onroad=onroad, car_fingerprint=fp, speed_kph=speed_ms * 3.6,
    accel_mps2=float(getattr(cs, "aEgo", 0.0) or 0.0),
    steering_angle_deg=float(getattr(cs, "steeringAngleDeg", 0.0) or 0.0),
    gear_text=gear,
    cruise_kph=(float(getattr(cruise, "speed", 0.0) or 0.0) * 3.6) if cruise is not None else None,
    cruise_display_state=cruise_display,
    lfa_active=bool(getattr(cc, "latActive", False)) if cc is not None else None,
    left_signal=bool(getattr(cs, "leftBlinker", False)), right_signal=bool(getattr(cs, "rightBlinker", False)),
    left_blindspot=bool(getattr(cs, "leftBlindspot", False)), right_blindspot=bool(getattr(cs, "rightBlindspot", False)),
    lanes=lanes, model_path=tuple(path), detected_vehicles=tuple(vehicles),
    radar_points=_radar_points(radar_tracks),
    corner_radar_supported=bool(getattr(radar_tracks, "points", None)),
    tpms=tpms, radar_info_mode=normalize_cluster_radar_info_mode(radar_info_mode),
    radar_display_mode=normalize_cluster_radar_display_mode(radar_display_mode),
    radar_source_color_mode=normalize_cluster_radar_source_color_mode(source_color_mode),
    fuel_gauge=getattr(cs, "fuelGauge", None), energy_gauge_label="battery",
    alert=alert, should_stop=bool(getattr(cs, "standstill", False)),
  )


def main(argv=None) -> int:
  parser = argparse.ArgumentParser(description="sunnypilot EV6 HUD/cluster renderer")
  parser.add_argument("--output", choices=("window",), default="window")
  parser.add_argument("--width", type=int, default=1920)
  parser.add_argument("--height", type=int, default=480)
  parser.add_argument("--fps", type=int, default=20)
  parser.add_argument("--theme", default="auto")
  parser.add_argument("--screen-mode", type=int, default=0)
  parser.add_argument("--language", default="ko")
  parser.add_argument("--no-fetch", action="store_true", help="disable EV6 parked-screen weather network fetch")
  args = parser.parse_args(argv)
  if args.no_fetch:
    os.environ["EV6_WEATHER_NO_FETCH"] = "1"

  import openpilot.cereal.messaging as messaging
  params = Params() if Params is not None else None
  theme_mode = normalize_cluster_theme_mode(_param_int(params, CLUSTER_THEME_PARAM, 0)) if args.theme == "auto" else args.theme
  renderer = ClusterUiRenderer(
    width=args.width, height=args.height, title="sunnypilot EV6 HUD",
    target_fps=max(1, args.fps), theme_mode=theme_mode, screen_mode=args.screen_mode,
    panel_layout=CLUSTER_PANEL_LAYOUT_DRIVING_LEFT, language=args.language, is_metric=True,
  )
  services = ["carState", "carParams", "modelV2", "radarState", "radarTracks", "carControl",
              "selfdriveState", "controlsState", "deviceState"]
  sm = messaging.SubMaster(services)
  try:
    renderer.open()
    while not renderer.should_close():
      sm.update(100)
      renderer.render_frame(build_state(sm, params))
      time.sleep(1.0 / max(1, args.fps))
  except KeyboardInterrupt:
    pass
  finally:
    renderer.close()
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
