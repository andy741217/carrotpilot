"""EV6: while we signal left, a word and a sound on the C4 when a faster car comes up in the left lane, or one is too close behind us there. all_aroundd.py
finds it out of all radars and the camera together (merge_gap.py). Nothing here moves the car"""
import math

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import Around
from openpilot.sunnypilot.selfdrive.controls.lib.merge_gap import WAIT

PARAM = "Ev6MergeGap"


class Merge(Around):
  merge = 0

  def take(self, data, t):
    super().take(data, t)
    self.merge = data.merge.state if data.merge.on else 0


class AroundAlerts:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.read, self.on = Params(), -math.inf, False
    self.around = Merge()

  def update(self, sm, events, now):
    """An error here must never stop the planner"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      if not self.on:
        if self.around.sock is not None:
          self.around.forget()
        return
      self.receive()
      if self.around.alive(now) and sm["carState"].gearShifter == car.CarState.GearShifter.drive and self.around.merge == WAIT:
        events.add(custom.OnroadEventSP.EventName.mergeWait)
    except Exception:
      cloudlog.exception("around alerts failed, off for this drive")
      self.supported = False

  def receive(self):
    self.around.receive()
