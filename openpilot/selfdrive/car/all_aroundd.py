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

EVERY = 0.05


def frames(event):
  """(address, bytes) of the radars and the camera, from the A-CAN: bus 1 with the ESCC, 0 without"""
  return [(f.address, bytes(f.dat)) for f in event.can if f.src <= 1 and f.address in SIZES and len(f.dat) == SIZES[f.address]]


def message(around, now):
  msg = messaging.new_message("allAround", valid=True)
  out = msg.allAround
  out.front, out.corner, out.camera = (around.alive(source, now) for source in (FRONT, CORNER, CAMERA))
  vehicles = out.init("vehicles", len(around.vehicles))
  for v, k in zip(vehicles, around.vehicles, strict=True):
    v.number, v.x, v.y, v.ahead, v.left, v.length, v.kind = k.number, k.x, k.y, k.ahead, k.left, k.length, k.kind
    v.accel, v.sources, v.sure = k.accel(), k.sources(now), k.sure()
  return msg


def main():
  config_realtime_process([0, 1, 2, 3], 5)
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  while CP.carFingerprint != "KIA_EV6":
    time.sleep(60)

  pm, sm = messaging.PubMaster(["allAround"]), messaging.SubMaster(["carState"])
  can = messaging.sub_sock("can")
  around, following, now = AllAround(), -math.inf, 0.0
  while True:
    sm.update(20)
    try:
      for raw in messaging.drain_sock_raw(can):
        event = messaging.log_from_bytes(raw)
        now = event.logMonoTime * 1e-9
        for address, data in frames(event):
          around.frame(now, address, data)
      if now < following or not sm.seen["carState"]:
        continue
      following = now + EVERY - min(max(now - following, 0.0), EVERY / 2)
      around.step(now, sm["carState"].vEgo, sm["carState"].steeringAngleDeg)
      pm.send("allAround", message(around, now))
    except Exception:
      cloudlog.exception("all around: begins anew")
      around = AllAround()


if __name__ == "__main__":
  main()
