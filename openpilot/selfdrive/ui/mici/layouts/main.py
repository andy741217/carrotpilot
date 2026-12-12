import pyray as rl
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout
from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsLayout
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.b1_badge import draw as draw_b1_badge
from openpilot.selfdrive.ui.widgets.carrot_web_dialog import CarrotWebDialog
from openpilot.selfdrive.ui.mici.layouts.onboarding import OnboardingWindow
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import Scroller
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.scroll_panel2 import ScrollState
from openpilot.selfdrive.ui.mici.onroad.debug_plot import DebugPlot

ONROAD_DELAY = 2.5  # seconds


def navigation_page_scroll(active: bool, was_visible: bool, offset: float, page_width: float) -> tuple[float, bool]:
  """Scroll adjustment when the navigation page appears or disappears.

  Pages are [alerts, home, road, (navigation), debug], so the road page
  sits at offset -2 * page_width. Inserting/removing navigation shifts the
  debug page by one page; return an offset delta that keeps a user who is
  on (or swiping past halfway to) debug in place, and flag a user left on
  the vanished navigation page so they can be returned to the road page
  instead of snapping onto debug.
  """
  if active == was_visible or page_width <= 0:
    return 0.0, False
  road_offset = -2 * page_width
  if active:
    return (-page_width if offset < road_offset - page_width / 2 else 0.0), False
  if offset < road_offset - 1.5 * page_width:
    return page_width, False
  return 0.0, offset < road_offset - page_width / 2


def on_navigation_page(offset: float, page_width: float, swiping: bool = False) -> bool:
  """Whether the user is on the navigation page (which must be visible).

  With navigation present the pages sit at offsets alerts 0, home
  -page_width, road -2 * page_width, navigation -3 * page_width and debug
  -4 * page_width, so navigation is the closest page between the halfway
  points to road and debug. While a finger is down between road and
  navigation the user is still choosing, so that counts too; the snap on
  release settles on whichever page they actually picked.
  """
  if page_width <= 0:
    return False
  if -3.5 * page_width <= offset < -2.5 * page_width:
    return True
  return swiping and -3.5 * page_width <= offset < -2 * page_width


class MiciMainLayout(Scroller):
  def __init__(self):
    super().__init__(snap_items=True, spacing=0, pad=0, scroll_indicator=False, edge_shadows=False)

    self._pm = messaging.PubMaster(['bookmarkButton'])

    self._prev_onroad = False
    self._prev_standstill = False
    self._onroad_time_delay: float | None = None
    self._setup = False

    # Initialize widgets
    self._home_layout = MiciHomeLayout()
    self._alerts_layout = MiciOffroadAlerts()
    self._settings_layout = SettingsLayout()
    self._onroad_layout = AugmentedRoadView(bookmark_callback=self._on_bookmark_clicked)
    self._navigation_layout = self._onroad_layout.navigation_layout
    self._debug_layout = DebugPlot()
    self._show_plot_mode = 0
    self._in_plot_mode = False

    # Initialize widget rects
    for widget in (self._home_layout, self._settings_layout, self._alerts_layout, self._onroad_layout,
                   self._navigation_layout, self._debug_layout):
      # TODO: set parent rect and use it if never passed rect from render (like in Scroller)
      widget.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))

    # Swipe left from the road page to navigation (only present while a
    # route is active), then on to debug; swipe right to go back.
    self._scroller.add_widgets([
      self._alerts_layout,
      self._home_layout,
      self._onroad_layout,
      self._navigation_layout,
      self._debug_layout,
    ])
    self._scroller.set_reset_scroll_at_show(False)

    # Disable scrolling when onroad is interacting with bookmark
    self._scroller.set_scrolling_enabled(lambda: not self._onroad_layout.is_swiping_left())

    # Set callbacks
    self._setup_callbacks()

    gui_app.add_nav_stack_tick(self._handle_transitions)
    gui_app.push_widget(self)

    # Start onboarding if terms or training not completed, make sure to push after self
    self._onboarding_window = OnboardingWindow(lambda: gui_app.pop_widgets_to(self))
    if not self._onboarding_window.completed:
      gui_app.push_widget(self._onboarding_window)

    # carrot_man
    self._last_carrot_cmd_idx = -1

  @staticmethod
  def _sync_screen_record_state(requested: bool) -> bool:
    recording = gui_app.is_recording()
    if requested != recording:
      ui_state.params.put_bool_nonblocking("ScreenRecord", recording)
    return recording

  def _handle_carrot_record_cmd(self, sm) -> bool:
    screen_record = ui_state.params.get_bool("ScreenRecord")
    if screen_record:
      gui_app.start_recording()
    else:
      gui_app.stop_recording()
    recording = self._sync_screen_record_state(screen_record)

    try:
      cm = sm['carrotMan']
      cmd_idx = int(cm.carrotCmdIndex)
      cmd = str(cm.carrotCmd)
      arg = str(cm.carrotArg)
    except Exception as e:
      print(f"Error reading carrotMan message: {e}")
      return recording

    if cmd_idx == self._last_carrot_cmd_idx or self._last_carrot_cmd_idx == -1:
      self._last_carrot_cmd_idx = cmd_idx
      return recording
    print(f"CarrotMan command received: {cmd} {arg} (index {cmd_idx})")
    self._last_carrot_cmd_idx = cmd_idx

    if not ui_state.started:
      gui_app.stop_recording()
      return self._sync_screen_record_state(screen_record)


    if cmd != "RECORD":
      return recording

    arg = arg.upper()
    if arg == "START":
      gui_app.start_recording()
    elif arg == "STOP":
      gui_app.stop_recording()
    elif arg == "TOGGLE":
      gui_app.toggle_recording()

    return self._sync_screen_record_state(screen_record)

  def _setup_callbacks(self):
    self._home_layout.set_callbacks(
      on_settings=lambda: gui_app.push_widget(self._settings_layout),
      on_carrot_web=lambda: gui_app.push_widget(CarrotWebDialog()),
    )
    self._onroad_layout.set_click_callback(lambda: self._scroll_to(self._home_layout))
    device.add_interactive_timeout_callback(self._on_interactive_timeout)

  def _scroll_to(self, layout: Widget):
    target_is_plot  = (layout is self._debug_layout)
    if not target_is_plot  and self._in_plot_mode:
      return
    self._in_plot_mode = target_is_plot
    layout_x = int(layout.rect.x)
    self._scroller.scroll_to(layout_x, smooth=True)

  def _user_on_navigation_page(self) -> bool:
    # A pushed widget (settings, dialogs) on top means the user is not
    # looking at the navigation page even if it is underneath.
    if not self._navigation_layout.is_visible or gui_app.get_active_widget() is not self:
      return False
    panel = self._scroller.scroll_panel
    swiping = panel.state in (ScrollState.PRESSED, ScrollState.MANUAL_SCROLL)
    if on_navigation_page(panel.get_offset(), self._rect.width, swiping):
      return True
    target = self._scroller._scrolling_to[0]
    return target is not None and on_navigation_page(target, self._rect.width)

  def _auto_return_to_road(self):
    """Auto-return to the road page, unless the user picked navigation.

    Road vs navigation is a manual choice while a route is active: driving
    starting, leaving standstill, or an interactive timeout must not yank
    the user off the navigation page. Every other page (home, alerts,
    settings, debug) keeps the existing auto-return behavior.
    """
    if self._user_on_navigation_page():
      # Drop an in-flight auto-scroll to the road page so it cannot finish
      # the yank after the user has swiped to navigation.
      target = self._scroller._scrolling_to[0]
      page_width = self._rect.width
      if target is not None and page_width > 0 and -2.5 * page_width < target <= -1.5 * page_width:
        self._scroller._scrolling_to = (None, False, False)
      return
    gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))

  def _update_navigation_page(self):
    was_visible = self._navigation_layout.is_visible
    active = self._onroad_layout.update_navigation()
    if active == was_visible:
      return

    page_width = self._rect.width
    panel = self._scroller.scroll_panel
    delta, return_to_road = navigation_page_scroll(active, was_visible, panel.get_offset(), page_width)
    if delta:
      panel.set_offset(panel.get_offset() + delta)

    # Keep an in-flight auto-scroll aimed at the same page (e.g. plot mode
    # heading to debug) and continuous with the shifted offset.
    target, block_interrupt, block_widget_interaction = self._scroller._scrolling_to
    target_delta = 0.0
    if target is not None:
      self._scroller._scrolling_to_filter.x += delta
      target_delta, _ = navigation_page_scroll(active, was_visible, target, page_width)
      if target_delta:
        self._scroller._scrolling_to = (target + target_delta, block_interrupt, block_widget_interaction)

    if return_to_road and not self._in_plot_mode and not target_delta:
      if panel.state in (ScrollState.PRESSED, ScrollState.MANUAL_SCROLL):
        # A smooth scroll would be cancelled by the finger still down and
        # the snap could land on debug; put the road page back directly.
        panel.set_offset(-2 * page_width)
        self._scroller._scrolling_to = (None, False, False)
      else:
        self._scroll_to(self._onroad_layout)

  def _render(self, _):
    # Update route state every frame so the navigation page appears and
    # disappears with the route even while it is off-screen.
    self._update_navigation_page()
    if not self._setup:
      if self._alerts_layout.active_alerts() > 0:
        self._scroller.scroll_to(self._alerts_layout.rect.x)
      else:
        self._scroller.scroll_to(self._rect.width)
      self._setup = True

    # Render
    super()._render(self._rect)
    # The runtime badge occupies y=12..48 in the HUD content area. Keep the
    # S3 link on a second row, aligned with it and clear of the side panel.
    draw_b1_badge(self._rect, top=52, right_margin=SIDE_PANEL_WIDTH + 24)

    self._handle_carrot_record_cmd(ui_state.sm)

  def _handle_transitions(self):
    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started

      # onroad: after delay, pop nav stack and scroll to onroad
      # offroad: immediately scroll to home, but don't pop nav stack (can stay in settings)
      if ui_state.started:
        self._onroad_time_delay = rl.get_time()
      else:
        self._scroll_to(self._home_layout)

    # FIXME: these two pops can interrupt user interacting in the settings
    if self._onroad_time_delay is not None and rl.get_time() - self._onroad_time_delay >= ONROAD_DELAY:
      self._auto_return_to_road()
      self._onroad_time_delay = None

    if ui_state.started:
      show_plot_mode = ui_state.params.get_int("ShowPlotMode")
      cluster_hud_connected = ui_state.params.get_bool("ClusterHudConnected")
      self._onroad_layout.set_cluster_hud_connected(
        cluster_hud_connected,
        ui_state.show_camera_with_cluster,
      )
      effective_plot_mode = 0 if cluster_hud_connected else show_plot_mode
      if effective_plot_mode != self._show_plot_mode:
        self._show_plot_mode = effective_plot_mode
        if self._show_plot_mode > 0:
          self._scroll_to(self._debug_layout)
        else:
          self._in_plot_mode = False
          self._scroll_to(self._onroad_layout)

    # When car leaves standstill, pop nav stack and scroll to onroad,
    # unless the user manually chose the navigation page
    CS = ui_state.sm["carState"]
    if not CS.standstill and self._prev_standstill:
      self._auto_return_to_road()
    self._prev_standstill = CS.standstill

  def _on_interactive_timeout(self):
    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started:
      # Don't pop if at standstill, or if the user chose navigation
      if not ui_state.sm["carState"].standstill:
        self._auto_return_to_road()
    else:
      # Screen turns off on timeout offroad, so pop immediately without animation
      gui_app.pop_widgets_to(self, instant=True)
      self._scroll_to(self._home_layout)

  def _on_bookmark_clicked(self):
    user_bookmark = messaging.new_message('bookmarkButton')
    user_bookmark.valid = True
    self._pm.send('bookmarkButton', user_bookmark)
