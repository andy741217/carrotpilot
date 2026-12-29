"""The turn signal that openpilot gives for the route by itself (selfdrive/car/nav_signal.py), as the go-ahead for the model to turn there."""
import math

import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.route import TURN, requested_turn

SERVICE = "customReservedRawData1"
STALE = 0.5  # s
# It comes on 100 m before the turn, but counts only at the junction: farther away the model could turn into another road.
# 5 s before it, like requested_turn: at 35 km/h the 30 m of before were 3 s, and the car turned in late
NEAR, FARTHEST, AHEAD = 30.0, 45.0, 5.0  # m, m, s
CAREFUL_SPEED = 20 * CV.MPH_TO_MS  # m/s, with NEAR: for the Parallax head, which sees only the lamp and could take it for a lane change
SPEED = 40 * CV.KPH_TO_MS  # m/s, as desire_helper.TURN_SPEED_MAX: lane changes begin at 50 km/h


class RouteSignal:
  def __init__(self, careful=False):
    self.farthest, self.speed = (NEAR, CAREFUL_SPEED) if careful else (FARTHEST, SPEED)
    self.sock = messaging.sub_sock(SERVICE, conflate=True)
    self.lit, self.time = "", -math.inf  # carState does not show it
    self.side = None

  def update(self, turn, v_ego: float, now: float) -> str | None:
    """'left' or 'right' at a turn of the route in the mode that also turns. turn: navigation.route.next_turn, None = no route"""
    try:
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.lit, self.time = bytes(msg.customReservedRawData1).decode(), msg.logMonoTime * 1e-9
      lit = self.lit if turn is not None and turn[3] == TURN and abs(now - self.time) < STALE and v_ego < self.speed else ""
      if not lit or lit != self.side:
        at_turn = bool(lit) and turn[0] <= min(max(NEAR, AHEAD * v_ego), self.farthest) and requested_turn(turn, max(v_ego, 1.0), False) == lit
        self.side = lit if at_turn else None  # then it stays until the signal goes off: the route counts the next turn halfway through this one
    except Exception:
      if self.side is not None:
        cloudlog.exception("route signal failed")
      self.side = None
    return self.side
