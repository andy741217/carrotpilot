#!/usr/bin/env python3
"""EV6: sends allAround, every vehicle around us once. See all_around.py"""
import math
import time

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.all_around import CAMERA, CORNER, FRONT, SIZES, AllAround
from openpilot.sunnypilot.selfdrive.controls.lib.merge_gap import MergeGap
from openpilot.sunnypilot.selfdrive.controls.lib.narrow import Narrow

EVERY = 0.05
OLD = 0.3      # s, without the driving model from then on
BUMPER = 1.52  # m from the camera to our front bumper


def frames(event):
  """(address, bytes) of the radars and the camera, from the A-CAN: bus 1 with the ESCC, 0 without"""
  return [(f.address, bytes(f.dat)) for f in event.can if f.src <= 1 and f.address in SIZES and len(f.dat) == SIZES[f.address]]


class Fusion:
  """The vehicles, and out of them the lane where we signal to and the room beside us"""
  def __init__(self):
    self.around, self.merge, self.narrow = AllAround(), MergeGap(), Narrow()

  def frame(self, t, address, data):
    self.around.frame(t, address, data)

  def step(self, now, CS, model=None):
    self.around.step(now, CS.vEgo, CS.steeringAngleDeg)
    msg = message(self.around, now)
    if self.merge is not None:
      try:  # it is only for the eyes, and what drives needs the vehicles
        self.next_lane(msg.allAround, now, CS)
      except Exception:
        cloudlog.exception("merge gap failed, off for this drive")
        self.merge = None
    if self.narrow is not None:
      try:  # only for the log
        self.room(msg.allAround, now, CS, model)
      except Exception:
        cloudlog.exception("narrow failed, off for this drive")
        self.narrow = None
    return msg

  def room(self, out, now, CS, model):
    way = ([x - BUMPER for x in model.position.x], [-y for y in model.position.y]) if model is not None else None
    self.narrow.update(self.around.standing, out.vehicles, CS.vEgo, CS.steeringAngleDeg, now, way)
    out.narrow.on = True
    out.narrow.left, out.narrow.right = self.narrow.sides
    if self.narrow.show is not None:
      out.narrow.place = True
      out.narrow.distance, out.narrow.roomLeft, out.narrow.roomRight, out.narrow.speed, out.narrow.accel = self.narrow.show

  def next_lane(self, out, now, CS):
    self.merge.update(out.vehicles, CS.vEgo, CS.steeringAngleDeg, CS.leftBlinker != CS.rightBlinker, self.around.alive(CORNER, now), now,
                      right=bool(CS.rightBlinker))
    if self.merge.show is not None:
      out.merge.state, out.merge.away, out.merge.faster, out.merge.arrives, out.merge.gap, out.merge.grows = self.merge.show
      out.merge.on, out.merge.right, out.merge.besideFaster = True, self.merge.right, self.merge.beside
      out.merge.ahead, out.merge.aheadFaster = self.merge.front


def message(around, now):
  msg = messaging.new_message("allAround", valid=True)
  out = msg.allAround
  out.front, out.corner, out.camera = (around.alive(source, now) for source in (FRONT, CORNER, CAMERA))
  vehicles = out.init("vehicles", len(around.vehicles))
  for v, k in zip(vehicles, around.vehicles, strict=True):
    v.number, v.x, v.y, v.ahead, v.left, v.length, v.kind = k.number, k.x, k.y, k.ahead, k.left, k.length, k.kind
    v.accel, v.sources, v.sure, v.trust = k.accel(), k.sources(now), k.sure(), min(k.trust, 10)
  out.still = [round(10 * q) for point in around.standing for q in point]
  return msg


def main():
  config_realtime_process([0, 1, 2, 3], 5)
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  while CP.carFingerprint != "KIA_EV6":
    time.sleep(60)

  pm, sm = messaging.PubMaster(["allAround"]), messaging.SubMaster(["carState", "modelV2"], poll="carState")
  can = messaging.sub_sock("can")
  fusion, following, now = Fusion(), -math.inf, 0.0
  while True:
    sm.update(20)
    try:
      for raw in messaging.drain_sock_raw(can):
        event = messaging.log_from_bytes(raw)
        now = event.logMonoTime * 1e-9
        for address, data in frames(event):
          fusion.frame(now, address, data)
      if now < following or not sm.seen["carState"]:
        continue
      following = now + EVERY - min(max(now - following, 0.0), EVERY / 2)
      pm.send("allAround", fusion.step(now, sm["carState"], sm["modelV2"] if sm.seen["modelV2"] and now - sm.logMonoTime["modelV2"] * 1e-9 < OLD else None))
    except Exception:
      cloudlog.exception("all around: begins anew")
      fusion = Fusion()


if __name__ == "__main__":
  main()
