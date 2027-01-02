"""Who makes us slow down. In longitudinalPlan all rules of ours look the same ("cruise"), so a log could not say which one it was. This one only looks:
it changes nothing of what the planner does.

by: "lead", "model" or "cruise" (the set speed) when openpilot itself asks for the least, else the name of our rule. without: what the planner would do
without that rule. Speeds that a rule asks for (a turn of the route, the arrival) act through the cruise control, so there without is not known: nan.
"""
import math

from openpilot.common.swaglog import cloudlog

LESS = 0.05   # m/s^2 that a rule takes away at least, before we name it
BRAKES = -0.3  # m/s^2, from there on it goes into the text log


class SlowReason:
  def __init__(self):
    self.by, self.accel, self.without, self.why, self.told = "", 0.0, math.nan, "", ""

  def update(self, base, rules, cap=None, why=None, off=False):
    """base: [(m/s^2, "lead", "model" or "cruise")] of openpilot itself. rules: {name: m/s^2} of ours.
    cap: the name of who has lowered the set speed, or None. why: {name: text}"""
    if off:
      self.by, self.accel, self.without, self.why, self.told = "", 0.0, math.nan, "", ""
      return
    least, source = min(base, key=lambda b: b[0])
    name = min(rules, key=rules.get, default=None)
    self.why = ""
    if name is not None and rules[name] < least - LESS:
      self.by, self.accel, self.without = name, rules[name], least
      self.why = (why or {}).get(name, "")
    else:
      self.by, self.accel, self.without = source, least, least
      if self.by == "cruise" and cap is not None:
        self.by, self.without = cap, math.nan
    brakes = self.by if self.accel < BRAKES else ""
    if brakes != self.told:
      self.told = brakes
      if brakes:
        cloudlog.info(f"slows: {self.by}, {self.accel:.1f} m/s^2, without it {self.without:.1f}. {self.why}")

  def fill(self, out):
    out.by, out.accel, out.without, out.why = self.by, float(self.accel), float(self.without), self.why
