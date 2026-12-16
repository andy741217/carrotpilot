import time

from openpilot.common.offroad_mode import parked_for_offroad_mode
from openpilot.selfdrive.ui.ui_state import ui_state


def restart_needed_callback(_):
  ui_state.params.put_bool("OnroadCycleRequested", True)


def can_toggle_offroad_mode() -> bool:
  if ui_state.params.get_bool("OffroadModeActive"):
    return ui_state.is_offroad()
  return ui_state.started and ui_state.ignition and parked_for_offroad_mode(ui_state.sm, time.monotonic())


def set_offroad_mode(enabled: bool) -> None:
  if can_toggle_offroad_mode():
    ui_state.params.put_bool("OffroadMode", enabled)
