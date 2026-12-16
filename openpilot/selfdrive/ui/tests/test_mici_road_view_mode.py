"""Exercise the real C4 mode/render methods without native display dependencies."""
import ast
import math
import re
from enum import Enum
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "mici" / "onroad" / "augmented_road_view.py"
MAIN_SOURCE = Path(__file__).parents[1] / "mici" / "layouts" / "main.py"


class CameraBase:
  def _render(self, rect):
    self.camera(rect)


@pytest.fixture
def screen():
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "AugmentedRoadView")
  cls.bases = [ast.Name(id="CameraBase", ctx=ast.Load())]
  cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef)
              and node.name in ("_road_view_mode", "_render", "set_cluster_hud_connected", "update_navigation")]
  state = SimpleNamespace(started=True, show_model_view=0, show_brightness_ratio=1.0, started_time=100.0, sm={})
  rl = Mock()
  rl.Rectangle.side_effect = lambda x, y, width, height: SimpleNamespace(x=x, y=y, width=width, height=height)
  namespace = {
    "CameraBase": CameraBase, "ui_state": state, "rl": rl, "SIDE_PANEL_WIDTH": 80,
    "time": SimpleNamespace(monotonic=lambda: 100.0),
    "gui_app": SimpleNamespace(is_recording=lambda: False), "messaging": Mock(),
    "native_draw": SimpleNamespace(active=lambda: False),
    "native_geometry": SimpleNamespace(active=lambda: False),
    "native_text": SimpleNamespace(active=lambda: False),
  }
  exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(SOURCE), "exec"), namespace)
  view = namespace["AugmentedRoadView"]()
  for name in ("camera", "_refresh_plot_mode", "_switch_stream_if_needed", "_update_calibration",
               "_model_renderer", "_hud_renderer", "_vision_renderer", "_alert_renderer", "_driver_state_renderer",
               "_traffic_light", "_confidence_ball", "_bookmark_icon", "_offroad_label", "_pm", "_overlay_state", "client"):
    setattr(view, name, Mock())
  view.stream_type = 0
  view.rect = SimpleNamespace(x=0, y=0, width=540, height=960)
  view._fade_texture = object()
  view._plot_mode = 0
  view._alert_renderer.will_render.return_value = (None, False)
  view._render_diagnostics = Mock()
  view._render_diagnostics.values = {}
  view._render_diagnostics.call.side_effect = lambda label, callback, *args: callback(*args)
  view.set_cluster_hud_connected(False)
  return view, state, rl


@pytest.mark.parametrize("mode", range(4))
@pytest.mark.parametrize("ratio", (0.0, 0.5, 1.0))
@pytest.mark.parametrize("brightness", (0, 5, 50, 100))
def test_mode_applies_at_onroad_start_at_every_brightness(screen, mode, ratio, brightness):
  view, state, _ = screen
  state.show_model_view = mode
  state.show_brightness_ratio = ratio
  state.sm = {"deviceState": SimpleNamespace(screenBrightnessPercent=brightness)}
  assert view._road_view_mode() == mode


def test_live_mode_changes_do_not_need_brightness_telemetry(screen):
  view, state, _ = screen
  for mode in (3, 1, 2, 0):
    state.show_model_view = mode
    assert view._road_view_mode() == mode


@pytest.mark.parametrize("mode", range(4))
def test_offroad_keeps_the_normal_view(screen, mode):
  view, state, _ = screen
  state.started = False
  state.show_model_view = mode
  assert view._road_view_mode() == 0


@pytest.mark.parametrize("stored,expected", ((-1, 0), (4, 3)))
def test_out_of_range_values_are_bounded(screen, stored, expected):
  view, state, _ = screen
  state.show_model_view = stored
  assert view._road_view_mode() == expected


@pytest.mark.parametrize("mode,camera,model", ((0, True, True), (1, True, False), (2, False, True), (3, False, False)))
@pytest.mark.parametrize("connected,show_camera", ((False, False), (True, False), (True, True)))
def test_render_combinations_preserve_alerts_and_cluster_preference(screen, mode, camera, model, connected, show_camera):
  view, state, rl = screen
  state.show_model_view = mode
  view.set_cluster_hud_connected(connected, show_camera)
  suppressed = connected and not show_camera
  view._render(None)
  assert view.camera.call_count == int(camera and not suppressed)
  assert view._model_renderer.render.call_count == int(model and not suppressed)
  assert rl.draw_rectangle_rec.call_count == int(suppressed or not camera)
  view._hud_renderer.render.assert_called_once()
  view._alert_renderer.render.assert_called_once()
  view._driver_state_renderer.draw_onroad.assert_called_once()
  # Navigation is a separate page now; the road view never shrinks to half.
  assert view._content_rect.width == view.rect.width - 80


@pytest.mark.parametrize("active", (True, False))
def test_update_navigation_controls_page_visibility(screen, active):
  view, state, _ = screen
  view._navigation = Mock()
  view._navigation.update.return_value = active
  view.navigation_layout = Mock()
  assert view.update_navigation() is active
  view._navigation.update.assert_called_once_with(state.started, state.started_time)
  view.navigation_layout.set_visible.assert_called_once_with(active)
  assert view.navigation_layout.prefetch.call_count == int(active)


class _Widget:
  def __init__(self):
    self.rect = SimpleNamespace(x=0, y=0, width=0, height=0)
    self._visible = True

  @property
  def is_visible(self):
    return self._visible

  def set_visible(self, visible):
    self._visible = visible


def _navigation_layout():
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "NavigationLayout")
  cls.bases = [ast.Name(id="_Widget", ctx=ast.Load())]
  rl = Mock()
  rl.Rectangle.side_effect = lambda x, y, width, height: SimpleNamespace(x=x, y=y, width=width, height=height)
  namespace = {"_Widget": _Widget, "rl": rl, "SIDE_PANEL_WIDTH": 60,
               "time": SimpleNamespace(monotonic=lambda: 100.0),
               "ui_state": SimpleNamespace(started=True)}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(SOURCE), "exec"), namespace)
  parts = [Mock() for _ in range(5)]
  layout = namespace["NavigationLayout"](*parts)
  layout.rect = SimpleNamespace(x=540, y=0, width=540, height=960)
  return layout, parts


def test_navigation_page_is_full_width_and_keeps_alerts():
  layout, (navigation, alert, driver, traffic, confidence) = _navigation_layout()
  assert not layout.is_visible  # hidden until a route is active
  alert.will_render.return_value = (object(), False)
  traffic.is_visible.return_value = False
  layout._render(None)
  map_rect, now = navigation.render.call_args.args
  assert (map_rect.x, map_rect.width, now) == (540, 480, 100.0)
  alert.render.assert_called_once_with(map_rect)
  driver.draw_onroad.assert_called_once_with(layout.rect, True)
  traffic.render.assert_called_once_with(layout.rect)
  confidence.render.assert_called_once_with(layout.rect)


def _main_namespace():
  tree = ast.parse(MAIN_SOURCE.read_text(encoding="utf-8"))
  helpers = [node for node in tree.body if isinstance(node, ast.FunctionDef)
             and node.name in ("navigation_page_scroll", "on_navigation_page")]
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "MiciMainLayout")
  cls.bases = [ast.Name(id="object", ctx=ast.Load())]
  cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef)
              and node.name in ("_update_navigation_page", "_user_on_navigation_page", "_auto_return_to_road",
                                "_handle_transitions", "_on_interactive_timeout")]

  class ScrollState(Enum):
    STEADY = 0
    PRESSED = 1
    MANUAL_SCROLL = 2
    AUTO_SCROLL = 3

  gui_app = Mock()
  gui_app.widget_in_stack.return_value = False
  gui_app.pop_widgets_to.side_effect = lambda widget, callback=None, instant=False: callback() if callback else None
  params = Mock()
  params.get_int.return_value = 0
  params.get_bool.return_value = False
  ui_state = SimpleNamespace(started=True, params=params, show_camera_with_cluster=False,
                             sm={"carState": SimpleNamespace(standstill=False)})
  namespace = {"ScrollState": ScrollState, "gui_app": gui_app, "ui_state": ui_state,
               "rl": SimpleNamespace(get_time=lambda: 100.0), "ONROAD_DELAY": 2.5}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[*helpers, cls], type_ignores=[])), str(MAIN_SOURCE), "exec"), namespace)
  return namespace, tree


# Page width 540: alerts 0, home -540, road -1080, navigation -1620, debug -2160.
@pytest.mark.parametrize("active,was_visible,offset,expected", (
  (True, False, -1080, (0.0, False)),    # route starts while on road: no jump
  (True, False, -1620, (-540, False)),   # route starts while on debug: keep debug in place
  (False, True, -1080, (0.0, False)),    # route ends while on road: no jump
  (False, True, -1620, (0.0, True)),     # route ends while on navigation: back to road
  (False, True, -2160, (540, False)),    # route ends while on debug: keep debug in place
  (True, True, -1620, (0.0, False)),
  (False, False, -1620, (0.0, False)),
))
def test_navigation_page_scroll(active, was_visible, offset, expected):
  namespace, _ = _main_namespace()
  assert namespace["navigation_page_scroll"](active, was_visible, offset, 540) == expected


def _main_layout(active, was_visible, offset, state_name="STEADY"):
  namespace, _ = _main_namespace()
  layout = namespace["MiciMainLayout"]()
  layout._rect = SimpleNamespace(width=540)
  layout._in_plot_mode = False
  layout._prev_onroad = True
  layout._prev_standstill = False
  layout._onroad_time_delay = None
  layout._show_plot_mode = 0
  layout._home_layout = Mock()
  layout._debug_layout = Mock()
  layout._onboarding_window = Mock()
  layout._navigation_layout = SimpleNamespace(is_visible=was_visible)
  layout._onroad_layout = Mock()
  layout._onroad_layout.update_navigation.return_value = active
  panel = Mock()
  panel.get_offset.return_value = offset
  panel.state = namespace["ScrollState"][state_name]
  layout._scroller = SimpleNamespace(scroll_panel=panel, _scrolling_to=(None, False, False),
                                     _scrolling_to_filter=SimpleNamespace(x=offset))
  layout._scroll_to = Mock()
  layout._gui_app = namespace["gui_app"]
  layout._gui_app.get_active_widget.return_value = layout
  layout._ui_state = namespace["ui_state"]
  return layout, panel


def test_route_ending_on_navigation_page_returns_to_road():
  layout, panel = _main_layout(active=False, was_visible=True, offset=-1620)
  layout._update_navigation_page()
  layout._scroll_to.assert_called_once_with(layout._onroad_layout)
  panel.set_offset.assert_not_called()


def test_route_ending_mid_swipe_puts_road_page_back_directly():
  layout, panel = _main_layout(active=False, was_visible=True, offset=-1500, state_name="MANUAL_SCROLL")
  layout._update_navigation_page()
  panel.set_offset.assert_called_once_with(-1080)
  layout._scroll_to.assert_not_called()


@pytest.mark.parametrize("active,was_visible,offset,expected", (
  (True, False, -1620, -2160),   # navigation inserted before debug
  (False, True, -2160, -1620),   # navigation removed before debug
))
def test_navigation_page_change_keeps_debug_page_in_place(active, was_visible, offset, expected):
  layout, panel = _main_layout(active=active, was_visible=was_visible, offset=offset)
  layout._update_navigation_page()
  panel.set_offset.assert_called_once_with(expected)
  layout._scroll_to.assert_not_called()



# Road vs navigation is a manual choice: auto-return must not yank the user
# off the navigation page, but every other page keeps auto-returning.
@pytest.mark.parametrize("offset,swiping,expected", (
  (0, False, False),        # alerts
  (-540, False, False),     # home
  (-1080, False, False),    # road
  (-1350, False, False),    # halfway road/navigation: not chosen yet
  (-1351, False, True),
  (-1620, False, True),     # navigation
  (-1890, False, True),     # halfway navigation/debug
  (-1891, False, False),
  (-2160, False, False),    # debug
  (-1200, True, True),      # finger down, swiping road -> navigation
  (-1080, True, False),     # finger down on road, not swiping yet
  (-900, True, False),      # swiping home -> road
))
def test_on_navigation_page(offset, swiping, expected):
  namespace, _ = _main_namespace()
  assert namespace["on_navigation_page"](offset, 540, swiping) == expected
  assert not namespace["on_navigation_page"](offset, 0, swiping)


def test_leaving_standstill_keeps_manual_navigation_page():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1620)
  layout._prev_standstill = True
  layout._handle_transitions()
  layout._gui_app.pop_widgets_to.assert_not_called()
  layout._scroll_to.assert_not_called()


@pytest.mark.parametrize("offset", (0, -540, -2160))  # alerts, home, debug
def test_leaving_standstill_still_returns_from_other_pages(offset):
  layout, _ = _main_layout(active=True, was_visible=True, offset=offset)
  layout._prev_standstill = True
  layout._handle_transitions()
  layout._gui_app.pop_widgets_to.assert_called_once()
  layout._scroll_to.assert_called_once_with(layout._onroad_layout)


def test_leaving_standstill_mid_swipe_to_navigation_is_manual():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1200, state_name="MANUAL_SCROLL")
  layout._prev_standstill = True
  layout._handle_transitions()
  layout._gui_app.pop_widgets_to.assert_not_called()
  layout._scroll_to.assert_not_called()


def test_pushed_widget_over_navigation_still_auto_returns():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1620)
  layout._gui_app.get_active_widget.return_value = Mock()  # settings on top
  layout._prev_standstill = True
  layout._handle_transitions()
  layout._gui_app.pop_widgets_to.assert_called_once()
  layout._scroll_to.assert_called_once_with(layout._onroad_layout)


def test_interactive_timeout_keeps_manual_navigation_page():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1620)
  layout._on_interactive_timeout()
  layout._gui_app.pop_widgets_to.assert_not_called()
  layout._scroll_to.assert_not_called()


@pytest.mark.parametrize("offset,visible", ((-540, True), (-2160, True), (-1620, False)))
def test_interactive_timeout_still_returns_from_other_pages(offset, visible):
  # -1620 with navigation hidden is the debug page, not navigation.
  layout, _ = _main_layout(active=visible, was_visible=visible, offset=offset)
  layout._on_interactive_timeout()
  layout._gui_app.pop_widgets_to.assert_called_once()
  layout._scroll_to.assert_called_once_with(layout._onroad_layout)


@pytest.mark.parametrize("offset,expected_calls", ((-1620, 0), (-540, 1)))
def test_onroad_start_delay_respects_manual_navigation_page(offset, expected_calls):
  layout, _ = _main_layout(active=True, was_visible=True, offset=offset)
  layout._onroad_time_delay = 0.0
  layout._ui_state.sm["carState"].standstill = True
  layout._handle_transitions()
  assert layout._onroad_time_delay is None
  assert layout._gui_app.pop_widgets_to.call_count == expected_calls
  assert layout._scroll_to.call_count == expected_calls


def test_manual_navigation_cancels_in_flight_auto_scroll_to_road():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1620)
  layout._scroller._scrolling_to = (-1080, False, False)
  layout._on_interactive_timeout()
  assert layout._scroller._scrolling_to == (None, False, False)
  layout._scroll_to.assert_not_called()


def test_plot_mode_transitions_unchanged_from_navigation_page():
  layout, _ = _main_layout(active=True, was_visible=True, offset=-1620)
  layout._ui_state.sm["carState"].standstill = True
  layout._ui_state.params.get_int.return_value = 1
  layout._handle_transitions()
  layout._scroll_to.assert_called_once_with(layout._debug_layout)

  layout._scroll_to.reset_mock()
  layout._ui_state.params.get_int.return_value = 0
  layout._in_plot_mode = True
  layout._handle_transitions()
  layout._scroll_to.assert_called_once_with(layout._onroad_layout)


def test_navigation_page_sits_between_road_and_debug():
  tree = ast.parse(MAIN_SOURCE.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "MiciMainLayout")
  init = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "__init__")
  add_widgets = next(node for node in ast.walk(init)
                     if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "add_widgets")
  pages = [elt.attr for elt in add_widgets.args[0].elts]
  assert pages == ["_alerts_layout", "_home_layout", "_onroad_layout", "_navigation_layout", "_debug_layout"]
  render = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "_render")
  calls = [node.func.attr for node in ast.walk(render)
           if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)]
  assert calls.index("_update_navigation_page") < calls.index("_render")


def _navigation_label(primary, maneuver_type, modifier, distance=178.0):
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  func = next(node for node in tree.body
              if isinstance(node, ast.FunctionDef) and node.name == "navigation_instruction_zh_tw")
  namespace = {"math": math, "re": re}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[func], type_ignores=[])), str(SOURCE), "exec"), namespace)
  instruction = SimpleNamespace(maneuverPrimaryText=primary, maneuverType=maneuver_type,
                                maneuverModifier=modifier, maneuverDistance=distance)
  return namespace["navigation_instruction_zh_tw"](instruction)


@pytest.mark.parametrize("primary,maneuver_type,modifier,expected", (
  # Road name gains the turn direction instead of discarding it.
  ("中正路 / 226", "turn", "right", "178 公尺　右轉 中正路 / 226"),
  ("中正路", "turn", "left", "178 公尺　左轉 中正路"),
  ("中正路", "turn", "slight left", "178 公尺　靠左 中正路"),
  ("中正路", "turn", "sharp right", "178 公尺　大幅右轉 中正路"),
  ("中正路", "turn", "uturn", "178 公尺　迴轉 中正路"),
  ("中正路", "continue", "straight", "178 公尺　直行 中正路"),
  ("中正路", "end of road", "left", "178 公尺　左轉 中正路"),
  ("中正路", "fork", "slight right", "178 公尺　右側分岔 中正路"),
  ("中正路", "off ramp", "left", "178 公尺　左側出口 中正路"),
  ("中正路", "on ramp", "slight right", "178 公尺　駛入匝道 中正路"),
  ("中正路", "merge", "slight left", "178 公尺　匯入車道 中正路"),
  ("中正路", "roundabout", "slight right", "178 公尺　進入圓環 中正路"),
  ("中正路", "exit rotary", "right", "178 公尺　離開圓環 中正路"),
  ("中正路226號", "arrive", "straight", "178 公尺　抵達 中正路226號"),
  # No usable road name: direction phrase only, as before.
  ("", "turn", "right", "178 公尺　右轉"),
  ("우회전", "turn", "right", "178 公尺　右轉"),
  ("", "arrive", "straight", "178 公尺　抵達目的地"),
  ("", "invalid", "", "178 公尺　依導航路線行駛"),
  # Upstream already replaced the text with a direction phrase: no doubling.
  ("右轉", "turn", "right", "178 公尺　右轉"),
  ("靠左", "fork", "slight left", "178 公尺　靠左"),
  ("左側出口", "off ramp", "left", "178 公尺　左側出口"),
  ("右轉 中正路", "turn", "right", "178 公尺　右轉 中正路"),
  # Unknown maneuver or notification: keep the source text as-is.
  ("中正路", "invalid", "", "178 公尺　中正路"),
  ("中正路", "", "", "178 公尺　中正路"),
  ("前方施工", "notification", "straight", "178 公尺　前方施工"),
))
def test_navigation_label_includes_turn_direction(primary, maneuver_type, modifier, expected):
  assert _navigation_label(primary, maneuver_type, modifier) == expected


def test_navigation_label_without_finite_distance():
  assert _navigation_label("中正路", "turn", "right", distance=math.inf) == "右轉 中正路"


def test_navigation_label_chars_are_in_font_atlas():
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  func = next(node for node in tree.body
              if isinstance(node, ast.FunctionDef) and node.name == "navigation_instruction_zh_tw")
  label_chars = {char for node in ast.walk(func) if isinstance(node, ast.Constant) and isinstance(node.value, str)
                 for char in node.value if "\u4e00" <= char <= "\u9fff"}
  fonts = ast.parse((SOURCE.parents[3] / "assets" / "fonts" / "process.py").read_text(encoding="utf-8"))
  atlas = next(node.value.value for node in fonts.body if isinstance(node, ast.Assign)
               and any(isinstance(target, ast.Name) and target.id == "C4_NAVIGATION_CHARS" for target in node.targets))
  assert label_chars <= set(atlas)
