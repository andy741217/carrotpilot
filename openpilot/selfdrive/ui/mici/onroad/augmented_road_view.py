import time
import numpy as np
import raylib_nb as rl
from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import AlertRenderer
from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.mici.onroad.long_indicator import LongIndicator
from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer, adjacent_corner_targets
from openpilot.selfdrive.ui.mici.onroad.map_page import MapPage
from openpilot.selfdrive.ui.mici.onroad.radar_pages import RadarPages, SpasMonitor, lead_source, radar_rows
from openpilot.selfdrive.ui.mici.onroad.radar_view import draw_radar, fresh
from openpilot.selfdrive.ui.mici.onroad.navigation import NavigationPanel, PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import ConfidenceBall
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView
from openpilot.system.ui.lib.application import FontWeight, gui_app, MousePos, MouseEvent, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets import Widget
from openpilot.common.constants import CV
from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from enum import IntEnum
from pathlib import Path

if gui_app.sunnypilot_ui():
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP as HudRenderer
  from openpilot.selfdrive.ui.sunnypilot.ui_state import OnroadTimerStatus

OpState = log.SelfdriveState.OpenpilotState
CALIBRATED = log.ExtrinsicsCalibration.Status.calibrated
NARROW_ROAD_CAM = VisionStreamType.VISION_STREAM_NARROW_ROAD
WIDE_CAM = VisionStreamType.VISION_STREAM_WIDE_ROAD
VisualAlert = car.CarControl.HUDControl.VisualAlert
DM_ALERTS = ('driverDistracted2', 'driverDistracted3')
UNCOLORED_ALERTS = ('brakeHold', 'resumeRequired', 'laneChangeBlocked', 'driverUnresponsive1', 'driverUnresponsive2', 'driverUnresponsive3')
DEFAULT_DEVICE_CAMERA = DEVICE_CAMERAS["tici", "ar0231"]


class BookmarkState(IntEnum):
  HIDDEN = 0
  DRAGGING = 1
  TRIGGERED = 2

WIDE_CAM_MAX_SPEED = 5.0  # m/s (11 mph)
ROAD_CAM_MIN_SPEED = 10.0  # m/s (22 mph)

CAM_Y_OFFSET = 20
LEFT_COLUMN_WIDTH = 92


class BookmarkIcon(Widget):
  PEEK_THRESHOLD = 150 # If icon peeks out this much, snap it fully visible
  FULL_VISIBLE_OFFSET = 200  # How far onscreen when fully visible
  HIDDEN_OFFSET = -50  # How far offscreen when hidden

  def __init__(self, bookmark_callback):
    super().__init__()
    self._bookmark_callback = bookmark_callback
    self._icon = gui_app.texture("icons_mici/onroad/bookmark.png", 180, 180)
    self._filled_icon = gui_app.texture("icons_mici/onroad/bookmark_fill.png", 180, 180)
    self._offset_filter = BounceFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._active_alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    # State
    self._interacting = False
    self._state = BookmarkState.HIDDEN
    self._swipe_start_x = 0.0
    self._swipe_current_x = 0.0
    self._is_swiping = False
    self._is_swiping_left: bool = False
    self._triggered_time: float = 0.0
    self._triggered_duration = 1.5
    self._swipe_expired = False

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._is_swiping_left

  def interacting(self):
    interacting, self._interacting = self._interacting, False
    return interacting

  def _update_state(self):
    if self._state == BookmarkState.TRIGGERED and rl.get_time() - self._triggered_time >= self._triggered_duration:
      self._state = BookmarkState.HIDDEN
      self._swipe_expired = self._is_swiping

    swipe_offset = self._swipe_start_x - self._swipe_current_x
    armed = self._state == BookmarkState.DRAGGING and swipe_offset > self.PEEK_THRESHOLD
    if self._state == BookmarkState.DRAGGING:
      # Snap to the released position when armed, while allowing further dragging or cancellation.
      if armed:
        swipe_offset += self.FULL_VISIBLE_OFFSET - self.PEEK_THRESHOLD
      swipe_offset = min(swipe_offset, self.FULL_VISIBLE_OFFSET + 50)
      self._offset_filter.update(swipe_offset)

    elif self._state == BookmarkState.TRIGGERED:
      # Let another left swipe move the same bookmark.
      offset = self.FULL_VISIBLE_OFFSET
      if self._is_swiping and self._is_swiping_left:
        offset += min(swipe_offset, 50)
      self._offset_filter.update(offset)

    elif self._state == BookmarkState.HIDDEN:
      self._offset_filter.update(self.HIDDEN_OFFSET)

      if self._offset_filter.x < 1e-3:
        self._interacting = False

    self._active_alpha.update(float(armed or self._state == BookmarkState.TRIGGERED))

  def _handle_mouse_event(self, mouse_event: MouseEvent):
    if not ui_state.started:
      return

    if mouse_event.left_pressed:
      if self._state == BookmarkState.TRIGGERED:
        self._triggered_time = rl.get_time()
        self._triggered_duration = 0.5

      # Store relative position within widget
      self._swipe_start_x = mouse_event.pos.x
      self._swipe_current_x = mouse_event.pos.x
      self._is_swiping = True
      self._is_swiping_left = False
      self._swipe_expired = False

    elif mouse_event.left_down and self._is_swiping:
      self._swipe_current_x = mouse_event.pos.x
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      self._is_swiping_left = swipe_offset > 0
      if self._is_swiping_left:
        self._interacting = True
        if self._state == BookmarkState.HIDDEN and not self._swipe_expired:
          self._state = BookmarkState.DRAGGING

    elif mouse_event.left_released:
      if self._is_swiping and self._state == BookmarkState.DRAGGING:
        swipe_distance = self._swipe_start_x - self._swipe_current_x

        # If peeking past threshold, transition to animating to fully visible and bookmark
        if swipe_distance > self.PEEK_THRESHOLD:
          self._state = BookmarkState.TRIGGERED
          self._triggered_time = rl.get_time()
          self._triggered_duration = 1.5
          self._bookmark_callback()
        else:
          # Otherwise, transition back to hidden
          self._state = BookmarkState.HIDDEN

      # Reset swipe state
      self._is_swiping = False
      self._is_swiping_left = False

  def _render(self, _):
    """Render the bookmark icon."""
    if self._offset_filter.x > 0:
      icon_x = self.rect.x + self.rect.width - round(self._offset_filter.x)
      icon_y = self.rect.y + (self.rect.height - self._icon.height) / 2  # Vertically centered
      for icon, alpha in ((self._icon, 1.0 - self._active_alpha.x), (self._filled_icon, self._active_alpha.x)):
        rl.draw_texture_ex(icon, rl.Vector2(icon_x, icon_y), 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))


class AugmentedRoadView(CameraView):
  def _draw_corner_radar_badges(self):
    sm = ui_state.sm
    if (ui_state.CP is None or ui_state.CP.carFingerprint != "KIA_EV6"
        or not sm.alive["radarTracks"] or not sm.valid["radarTracks"]
        or not ui_state.received_since_started("radarTracks")):
      return

    rect = self._content_rect
    for side, distance in adjacent_corner_targets(sm["radarTracks"].points).items():
      x = int(rect.x + rect.width * (0.17 if side == "L" else 0.83))
      y = int(rect.y + rect.height * 0.58)
      label = f"{side} {distance:.0f}m"
      font = gui_app.font(FontWeight.BOLD)
      width = round(rl.measure_text_ex(font, label, 30, 0).x) + 28
      rl.draw_rectangle(x - width // 2, y - 23, width, 46, rl.Color(0, 0, 0, 205))
      rl.draw_text_ex(font, label, rl.Vector2(x - (width - 28) // 2, y - 15), 30, 0, rl.Color(110, 220, 255, 255))

  def __init__(self, bookmark_callback=None, stream_type: VisionStreamType = VisionStreamType.VISION_STREAM_NARROW_ROAD):
    super().__init__("camerad", stream_type)
    self._bookmark_callback = bookmark_callback
    self._set_placeholder_color(rl.BLACK)

    self.device_camera: DeviceCameraConfig | None = None
    self.view_from_calib = view_frame_from_device_frame.copy()
    self.view_from_wide_calib = view_frame_from_device_frame.copy()

    self._matrix_cache_key: tuple | None = None
    self._cached_matrix: np.ndarray | None = None
    self._content_rect = rl.Rectangle()
    self._last_click_time = 0.0

    # Bookmark icon with swipe gesture
    self._bookmark_icon = BookmarkIcon(bookmark_callback)
    self._pages = RadarPages()
    self._bev = True
    self._spas_socket = None
    self._radar_rect = None
    self._radar_press = None
    # Full-screen map. A tap on the radar panel opens it and a tap on the map closes it.
    self._map_page = MapPage(Path(Paths.mapd_root()), gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.MEDIUM),
                             measure_text_cached, RADAR_TO_CAMERA, cloudlog.warning)
    self._map_open = False

    self._navigation = NavigationPanel()
    self._model_renderer = ModelRenderer()
    self._hud_renderer = HudRenderer()
    self._long_indicator = LongIndicator()
    self._alert_renderer = AlertRenderer()
    self._driver_state_renderer = DriverStateRenderer(background=False)
    self._status = StatusFade(0.1)
    self._confidence_ball = ConfidenceBall()
    self._offroad_label = UnifiedLabel("start the car", 46, FontWeight.DISPLAY,
                                       text_color=rl.Color(255, 255, 255, 255),
                                       alignment=TextAlignment.LEFT,
                                       alignment_vertical=TextAlignmentVertical.TOP)
    self._offroad_sublabel = UnifiedLabel("to use sunnypilot", 40, FontWeight.ROMAN,
                                          text_color=rl.Color(255, 255, 255, int(255 * 0.65)),
                                          alignment=TextAlignment.LEFT)

    self._fade_texture = gui_app.texture("icons_mici/onroad/onroad_fade.png")

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return (self._radar_press is not None and not self._map_open) or self._bookmark_icon.is_swiping_left()

  def _update_state(self):
    super()._update_state()

    # update offroad label
    if ui_state.panda_type == log.PandaState.PandaType.unknown:
      self._offroad_label.set_text("openpilot starting")
      self._offroad_label.set_font_size(46)
      self._offroad_sublabel.set_text("system booting")
    elif ui_state.ignition and not ui_state.started:
      self._offroad_label.set_text("openpilot can't start")
      self._offroad_label.set_font_size(46)
      self._offroad_sublabel.set_text("check alerts")
    else:
      self._offroad_label.set_text("start the car")
      self._offroad_label.set_font_size(46)
      self._offroad_sublabel.set_text("to use sunnypilot")

  def _handle_mouse_press(self, mouse_pos: MousePos):
    self._radar_press = None
    if self._radar_rect and rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._radar_rect):
      self._radar_press = (mouse_pos.x, mouse_pos.y)
    else:
      super()._handle_mouse_press(mouse_pos)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    if self._radar_press is not None:
      x, y = self._radar_press
      self._radar_press = None
      dx, dy = mouse_pos.x - x, mouse_pos.y - y
      if self._map_open:
        if self._radar_rect and abs(dx) < 12 and abs(dy) < 12:
          self._map_open = False
      elif self._radar_rect and abs(dx) > max(35, abs(dy)):
        if self._pages.selected == 0 and not self._pages.automatic:
          self._bev = not self._bev
        else:
          self._pages.move(1 if dx < 0 else -1)
      elif self._radar_rect and abs(dx) < 12 and abs(dy) < 12:
        self._map_open = True
      return
    # Don't trigger click callback if bookmark was triggered
    if not self._bookmark_icon.interacting():
      super()._handle_mouse_release(mouse_pos)

  def _render(self, rect: rl.Rectangle):
    # Offroad shows the side panel in its disengaged state with text in the camera area
    if not ui_state.started:
      self._spas_socket = None
      self._xy_socket = None
      self._pages = RadarPages()
      self._radar_rect = self._radar_press = None
      self._map_open = False
      rl.draw_rectangle_rec(self.rect, rl.BLACK)
      self._render_offroad_text(rl.Rectangle(self.rect.x + SIDE_PANEL_WIDTH, self.rect.y, self.rect.width - SIDE_PANEL_WIDTH, self.rect.height))
      self._hud_renderer.set_wheel_critical_icon(False)
      self._driver_state_renderer.set_warning(False)
      self._render_left_panel(False)
      return

    self._switch_stream_if_needed(ui_state.sm)

    # Update calibration before rendering
    self._update_calibration()

    alert_to_render, not_animating_out = self._alert_renderer.will_render()
    show_navigation = ui_state.navigation_enabled and ui_state.nav_destination_set and alert_to_render is None

    ev6 = ui_state.CP is not None and ui_state.CP.carFingerprint == "KIA_EV6"
    cs = ui_state.sm["carState"] if ev6 and fresh(ui_state, "carState") else None
    page = self._pages.update(str(cs.gearShifter) if cs is not None else "", cs.vEgo if cs is not None else 0, rl.get_time())
    if page == 1:
      show_navigation = False
    # The parking header carries the normal reverse indication. Other alerts retain priority.
    reverse_alert = (page == 1 and alert_to_render is not None and alert_to_render.alert_type == "reverseGear/permanent"
                     and alert_to_render.status == log.SelfdriveState.AlertStatus.normal)
    panel = ev6 and str(cs.gearShifter if cs is not None else "") != "reverse" and not show_navigation and (alert_to_render is None or reverse_alert)
    full = panel and page == 1
    if panel and self._map_open and alert_to_render is None:  # any alert brings the camera view back
      self._render_map()
      return
    self._model_renderer.radar_panel = panel
    self._radar_rect = None
    side_panel = 0 if show_navigation else SIDE_PANEL_WIDTH
    if full:
      self._radar_rect = self.rect
    elif panel:
      side_panel = self.rect.width / 2
      self._radar_rect = rl.Rectangle(self.rect.x + SIDE_PANEL_WIDTH, self.rect.y,
                                      side_panel - SIDE_PANEL_WIDTH, self.rect.height)
    self._content_rect = rl.Rectangle(self.rect.x + side_panel, self.rect.y,
                                      self.rect.width - (PANEL_WIDTH if show_navigation else side_panel), self.rect.height)
    spas_label = None
    bev = panel and page == 0 and self._bev
    if panel and (page == 1 or bev):
      if self._spas_socket is None:
        self._spas_socket = messaging.sub_sock("can")
        self._spas = SpasMonitor()
        self._xy_socket = messaging.sub_sock("customReservedRawData0", conflate=True)
      xy_event = messaging.recv_one_or_none(self._xy_socket)
      if xy_event is not None and xy_event.valid:
        self._spas.observe_xy(xy_event.customReservedRawData0)
      # Bound UI work even when the CAN publisher is faster than the display.
      for _ in range(6):
        packet = messaging.recv_one_or_none(self._spas_socket)
        if packet is None:
          break
        self._spas.observe(packet)
      spas_label = self._spas.label(time.monotonic_ns())
    else:
      self._spas_socket = None
      self._xy_socket = None
    tracks = draw_radar(ui_state, self._radar_rect, page, self._pages.reverse, spas_label,
                        self._spas.samples(time.monotonic_ns()) if bev else None) if panel and not full else []

    # Enable scissor mode to clip all rendering within content rectangle boundaries
    # This creates a rendering viewport that prevents graphics from drawing outside the border
    rl.begin_scissor_mode(
      int(self._content_rect.x),
      int(self._content_rect.y),
      int(self._content_rect.width),
      int(self._content_rect.height)
    )

    # Render the base camera view
    super()._render(self._content_rect)

    # Draw all UI overlays
    self._model_renderer.render(self._content_rect)

    # Fade out bottom of overlays for looks
    rl.draw_texture_ex(self._fade_texture, rl.Vector2(self._content_rect.x, self._content_rect.y), 0.0, 1.0, rl.WHITE)
    if panel and not full:
      self._model_renderer.draw_radar_points(tracks)
    elif not ev6:
      self._draw_corner_radar_badges()


    self._hud_renderer.set_can_draw_top_icons(alert_to_render is None)
    # critical alerts show a warning icon where the torque bar is
    self._hud_renderer.set_torque_bar_hidden(alert_to_render is not None and alert_to_render.status == log.SelfdriveState.AlertStatus.critical)
    showing = alert_to_render is not None and not not_animating_out
    event = alert_to_render.alert_type.split('/')[0] if showing else ''
    warning = showing and event not in UNCOLORED_ALERTS and (alert_to_render.status != log.SelfdriveState.AlertStatus.normal or
                                                             alert_to_render.visual_alert == VisualAlert.steerRequired)
    self._hud_renderer.set_wheel_critical_icon(warning and event not in DM_ALERTS)
    self._driver_state_renderer.set_warning(warning and event in DM_ALERTS and (ui_state.status != UIStatus.DISENGAGED or ui_state.always_on_dm))
    self._alert_renderer.render(self._content_rect)
    self._hud_renderer.render(self._content_rect)

    self._confidence_ball.set_hidden(show_navigation or (alert_to_render is not None and not not_animating_out))
    self._confidence_ball.render(self._content_rect)

    # Draw fake rounded border
    rl.draw_rectangle_rounded_lines_ex(self._content_rect, 0.2 * 1.02, 10, 50, rl.BLACK)

    # End clipping region
    rl.end_scissor_mode()

    if full:
      draw_radar(ui_state, self._radar_rect, page, self._pages.reverse, spas_label)
    else:
      self._render_left_panel(show_navigation)

    # Custom UI extension point - add custom overlays here
    # Use self._content_rect for positioning within camera bounds
    if show_navigation:
      self._navigation.render(rl.Rectangle(self._content_rect.x + self._content_rect.width, self.rect.y, PANEL_WIDTH, self.rect.height))

    if not full:
      self._bookmark_icon.render(self._content_rect if panel else self.rect)
    if self._radar_press is not None:
      # Widget only dispatches release inside its bounds. Clear cancelled swipes too.
      if any(e.left_released and not rl.check_collision_point_rec(rl.Vector2(e.pos.x, e.pos.y), self.rect)
             for e in gui_app.mouse_events):
        self._radar_press = None

  def _render_map(self):
    self._spas_socket = self._xy_socket = None
    rect = rl.Rectangle(self.rect.x + SIDE_PANEL_WIDTH, self.rect.y, self.rect.width - SIDE_PANEL_WIDTH, self.rect.height)
    self._content_rect = self._radar_rect = rect
    rl.begin_scissor_mode(int(rect.x), int(rect.y), int(rect.width), int(rect.height))
    try:
      self._draw_map(rect)
    except Exception:  # an optional view must not take the UI down while driving
      cloudlog.exception("map page failed")
      self._map_open = False
    rl.draw_rectangle_rounded_lines_ex(rect, 0.2 * 1.02, 10, 50, rl.BLACK)
    rl.end_scissor_mode()
    self._hud_renderer.set_wheel_critical_icon(False)
    self._driver_state_renderer.set_warning(False)
    self._render_left_panel(False)

  def _draw_map(self, rect: rl.Rectangle):
    sm = ui_state.sm
    now = time.monotonic_ns()

    def age(service):
      return (now - sm.logMonoTime[service]) / 1e9

    cs = sm["carState"] if fresh(ui_state, "carState") else None
    radar = sm["radarTracks"] if fresh(ui_state, "radarTracks") else None
    if radar is not None and any(getattr(radar.errors, key) for key in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
      radar = None
    leads = []
    if fresh(ui_state, "radarState"):
      state = sm["radarState"]
      leads = [(lead.dRel, lead.yRel) for lead in (state.leadOne, state.leadTwo) if lead_source(lead)]
      if len(leads) == 2 and abs(leads[0][0] - leads[1][0]) < 3.0:  # both leads can be the same vehicle
        leads.pop()
    model_ok = fresh(ui_state, "modelV2")
    if model_ok and (sm.updated["modelV2"] or not self._map_page.curves):
      self._map_page.set_model(sm["modelV2"])
    gps = sm["gpsLocationSP"] if fresh(ui_state, "gpsLocationSP") else None
    metric = ui_state.is_metric
    speed = set_speed = None
    if cs is not None:
      speed = max(0.0, cs.vEgoCluster or cs.vEgo) * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)
      if 0 < cs.vCruiseCluster < 255:
        set_speed = cs.vCruiseCluster * (1 if metric else CV.KPH_TO_MPH)
    self._model_renderer.has_lead = bool(leads)
    self._map_page.draw(rect, speed=speed, set_speed=set_speed, metric=metric, engaged=ui_state.status != UIStatus.DISENGAGED,
                        gps=gps, gps_age=age("gpsLocationSP"), points=radar_rows(radar) if radar is not None else None,
                        radar_age=age("radarTracks"), leads=leads,
                        blind=(cs.leftBlindspot, cs.rightBlindspot) if cs is not None else (False, False),
                        model_ok=model_ok, v_ego=cs.vEgo if cs is not None else None)

  def _render_offroad_text(self, rect: rl.Rectangle):
    rect = rl.Rectangle(rect.x + 8, rect.y + 8, rect.width - 16, rect.height - 16)
    if not self._offroad_sublabel.text:
      self._offroad_label.render(rect)
      return
    gap = 8
    label_h = self._offroad_label.get_content_height(int(rect.width))
    sub_h = self._offroad_sublabel.get_content_height(int(rect.width))
    y = rect.y
    self._offroad_label.render(rl.Rectangle(rect.x, y, rect.width, label_h))
    self._offroad_sublabel.render(rl.Rectangle(rect.x, y + label_h + gap, rect.width, sub_h))

  def _render_left_panel(self, show_navigation: bool):
    # DMoji, longitudinal indicator, and steering wheel are centered in the black side panel on the left,
    # or in a column along the left edge of the camera when navigation takes the side panel
    left_rect = rl.Rectangle(self._rect.x, self._rect.y, SIDE_PANEL_WIDTH, self._rect.height)
    if show_navigation:
      left_rect = rl.Rectangle(self._content_rect.x, self._content_rect.y, LEFT_COLUMN_WIDTH, self._content_rect.height)

    # Grey out DMoji when disengaged unless AlwaysOnDM is enabled. In the side panel nothing overlaps it, otherwise it hides under the set speed
    self._driver_state_renderer.set_should_draw(not show_navigation or not self._hud_renderer.drawing_top_icons())
    self._driver_state_renderer.set_dimmed(1.0 if not ui_state.started else 0.0 if ui_state.always_on_dm else self._status.weight(UIStatus.DISENGAGED))
    self._driver_state_renderer.set_show_under_alerts(not show_navigation)
    # the 52px cone is centered 36px from the top left
    dm_size = self._driver_state_renderer.rect.width
    self._driver_state_renderer.set_position(left_rect.x + (left_rect.width - dm_size) / 2, left_rect.y + 36 - dm_size / 2)
    self._driver_state_renderer.render()
    self._long_indicator.set_should_draw(not show_navigation or not self._hud_renderer.drawing_top_icons())
    self._long_indicator.set_has_lead(ui_state.started and self._model_renderer.has_lead)
    self._long_indicator.render(left_rect)
    self._hud_renderer.render_steering_wheel(left_rect)

  def close(self):
    self._navigation.close()
    super().close()

  def _switch_stream_if_needed(self, sm):
    if sm['carParams'].openpilotLongitudinalControl and WIDE_CAM in self.available_streams:
      v_ego = sm['carState'].vEgo
      if v_ego < WIDE_CAM_MAX_SPEED:
        target = WIDE_CAM
      elif v_ego > ROAD_CAM_MIN_SPEED:
        target = NARROW_ROAD_CAM
      else:
        # Hysteresis zone - keep current stream
        target = self.stream_type
    else:
      target = NARROW_ROAD_CAM

    if self.stream_type != target:
      self.switch_stream(target)

  def _update_calibration(self):
    # Update device camera if not already set
    sm = ui_state.sm
    if not self.device_camera and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      self.device_camera = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]

    # Check if camera calibration data is available and valid
    if not (sm.updated["extrinsicsCalibration"] and sm.valid['extrinsicsCalibration']):
      return

    calib = sm['extrinsicsCalibration']
    if len(calib.rpyCalib) != 3 or calib.calStatus != CALIBRATED:
      return

    # Update view_from_calib matrix
    device_from_calib = rot_from_euler(calib.rpyCalib)
    self.view_from_calib = view_frame_from_device_frame @ device_from_calib

    # Update wide calibration if available
    if hasattr(calib, 'wideFromDeviceEuler') and len(calib.wideFromDeviceEuler) == 3:
      wide_from_device = rot_from_euler(calib.wideFromDeviceEuler)
      self.view_from_wide_calib = view_frame_from_device_frame @ wide_from_device @ device_from_calib

  def _calc_frame_matrix(self, rect: rl.Rectangle) -> np.ndarray:
    cache_key = (
      ui_state.sm.recv_frame['extrinsicsCalibration'],
      int(self._content_rect.width),
      int(self._content_rect.height),
      self.stream_type,
      round(ui_state.sm['carState'].vEgo, 1),
    )

    if cache_key == self._matrix_cache_key and self._cached_matrix is not None:
      return self._cached_matrix

    # Get camera configuration
    device_camera = self.device_camera or DEFAULT_DEVICE_CAMERA
    is_wide_camera = self.stream_type == WIDE_CAM
    intrinsic = device_camera.wide_road.intrinsics if is_wide_camera else device_camera.narrow_road.intrinsics
    calibration = self.view_from_wide_calib if is_wide_camera else self.view_from_calib
    if is_wide_camera:
      zoom = 0.7 * 1.5
    else:
      zoom = np.interp(ui_state.sm['carState'].vEgo, [10, 30], [0.8, 1.0])

    # Calculate transforms for vanishing point
    inf_point = np.array([1000.0, 0.0, 0.0])
    calib_transform = intrinsic @ calibration
    kep = calib_transform @ inf_point

    # Calculate center points and dimensions
    w, h = self._content_rect.width, self._content_rect.height
    cx, cy = intrinsic[0, 2], intrinsic[1, 2]

    # Ensure zoom views the whole area
    zoom = max(zoom, w / (2 * cx), h / (2 * cy))

    # Calculate max allowed offsets with margins
    margin = 5
    max_x_offset = max(0.0, cx * zoom - w / 2 - margin)
    max_y_offset = max(0.0, cy * zoom - h / 2 - margin)

    # Calculate and clamp offsets to prevent out-of-bounds issues
    try:
      if abs(kep[2]) > 1e-6:
        x_offset = np.clip((kep[0] / kep[2] - cx) * zoom, -max_x_offset, max_x_offset)
        y_offset = np.clip((kep[1] / kep[2] - cy) * zoom + CAM_Y_OFFSET, -max_y_offset, max_y_offset)
      else:
        x_offset, y_offset = 0, 0
    except (ZeroDivisionError, OverflowError):
      x_offset, y_offset = 0, 0

    # Cache the computed transformation matrix to avoid recalculations
    self._matrix_cache_key = cache_key
    self._cached_matrix = np.array([
      [zoom * 2 * cx / w, 0, -x_offset / w * 2],
      [0, zoom * 2 * cy / h, -y_offset / h * 2],
      [0, 0, 1.0]
    ])

    # built without rect.x/y so cache stays hot during scroll. ModelRenderer adds offset at draw time
    video_transform = np.array([
      [zoom, 0.0, (w / 2 - x_offset) - (cx * zoom)],
      [0.0, zoom, (h / 2 - y_offset) - (cy * zoom)],
      [0.0, 0.0, 1.0]
    ])
    self._model_renderer.set_transform(video_transform @ calib_transform)

    return self._cached_matrix

  def show_event(self):
    if gui_app.sunnypilot_ui():
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.RESUME)

  def hide_event(self):
    if gui_app.sunnypilot_ui():
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.PAUSE)


if __name__ == "__main__":
  gui_app.init_window("OnRoad Camera View")
  road_camera_view = AugmentedRoadView(lambda: None, stream_type=NARROW_ROAD_CAM)
  print("***press space to switch camera view***")
  try:
    for _ in gui_app.render():
      ui_state.update()
      if rl.is_key_released(rl.KeyboardKey.KEY_SPACE):
        if WIDE_CAM in road_camera_view.available_streams:
          stream = NARROW_ROAD_CAM if road_camera_view.stream_type == WIDE_CAM else WIDE_CAM
          road_camera_view.switch_stream(stream)
      road_camera_view.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  finally:
    road_camera_view.close()
