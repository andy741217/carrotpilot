"""The turn signal that openpilot gives for the route by itself (selfdrive/car/nav_signal.py), as the go-ahead for the model to turn there."""
import math

import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.route import TURN, requested_turn

SERVICE = "customReservedRawData1"
STALE = 0.5  # s
# It comes on 100 m before the turn, but counts only at the junction: farther away or faster a model could take it for a lane change
NEAR, SPEED = 30.0, 20 * CV.MPH_TO_MS  # m, m/s (the speed below which lane changes are off)


class RouteSignal:
  def __init__(self):
    self.sock = messaging.sub_sock(SERVICE, conflate=True)
    self.lit, self.time = "", -math.inf  # carState does not show it
    self.side = None

  def update(self, turn, v_ego: float, now: float) -> str | None:
    """'left' or 'right' at a turn of the route in the mode that also turns. turn: navigation.route.next_turn, None = no route"""
    try:
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.lit, self.time = bytes(msg.customReservedRawData1).decode(), msg.logMonoTime * 1e-9
      lit = self.lit if turn is not None and turn[3] == TURN and abs(now - self.time) < STALE and v_ego < SPEED else ""
      if not lit or lit != self.side:
        at_turn = bool(lit) and turn[0] <= NEAR and requested_turn(turn, max(v_ego, 1.0), False) == lit
        self.side = lit if at_turn else None  # then it stays until the signal goes off: the route counts the next turn halfway through this one
    except Exception:
      if self.side is not None:
        cloudlog.exception("route signal failed")
      self.side = None
    return self.side
