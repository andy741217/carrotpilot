"""Looks for a parking space by itself: with openpilot engaged and the button on the phone pressed the car creeps ahead, and stops where the car's own
parking can back into the space that the radars saw (mapweb/spaces.py). It only lowers the speed: steering, the car ahead, the model's own stops and the
AEB stay as they are.

Once it runs, nothing but the driver gets the car going again: accelerator, or off and on. A lost phone, an obstacle, the button again, or a long way
without a space all end in a stop that holds. Otherwise the car would speed up to the set speed next to parked cars.
"""
import math

CREEP = 1.3  # m/s
START_SPEED = 25 / 3.6
FRESH = 0.7  # s
FAR = 80.0  # m
DECEL, EARLY = 0.35, 1.0  # m/s^2 of the last metres, and how much before its mark the car has to be at walking pace: it follows a little late


class ParkSearch:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.session = 0
    self.on = self.held = False
    self.left = 0.0

  def read(self, sm, now):
    """(press, m to the mark or None, stop) or None without a fresh one"""
    if not getattr(sm, "seen", {}).get("parkSearch") or not 0.0 <= now - sm.logMonoTime["parkSearch"] / 1e9 < FRESH:
      return None
    order = sm["parkSearch"]
    return order.session, order.mark if order.hasMark and math.isfinite(order.mark) else None, order.stop

  def update(self, sm, now: float) -> float | None:
    """The most speed in m/s, 0 to stop and stay, None when it does not run"""
    CS, order = sm['carState'], self.read(sm, now)
    if order is not None and order[0] != self.session:
      self.session = order[0]  # one press starts once
      if sm['selfdriveState'].enabled and not order[2] and not CS.gasPressed and CS.vEgo < START_SPEED:
        self.on, self.held, self.left = True, False, FAR
    if not sm['selfdriveState'].enabled or CS.gasPressed:
      self.on = False
    if not self.on:
      return None
    self.left -= max(CS.vEgo, 0.0) * self.dt
    if order is None or order[2] or self.left <= 0:
      self.held = True
    if self.held:
      return 0.0
    go = order[1]
    if go is None:
      return CREEP
    if go <= 0.6:
      self.held = True
      return 0.0
    return min(CREEP, math.sqrt(2 * DECEL * max(go - EARLY, 0.0)) + 0.25)
