#!/usr/bin/env python3
"""EV6: looks at the road camera five times a second for a red or green light and says so (trafficLight), see controls/lib/traffic_light.py. Only numpy, on
one of the small cores, behind what drives the car. It runs only while Ev6TrafficLight is on, and it ends at nothing but its own message"""
import os
import time

from msgq.visionipc import VisionIpcClient

from openpilot.cereal import messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.traffic_light import TrafficLight, distance, lamps
from openpilot.system.mapweb.vehicle_types import focal_length, planes

PERIOD = 0.2
SMALL_CORES = (0, 1, 2, 3)
TOO_HOT = 2  # thermalStatus


def step_back():
  for f in (lambda: os.nice(10), lambda: os.sched_setaffinity(0, SMALL_CORES)):
    try:
      f()
    except (OSError, AttributeError):
      pass


def message(light, night, ms, focal, pitch, height, now):
  msg = messaging.new_message("trafficLight", valid=True)
  out = msg.trafficLight
  out.state, out.night, out.ms, out.looks = light.state or "", night, ms, len(light.looks)
  if light.state is not None and light.lamp is not None:
    a = light.lamp
    out.since = now - light.since
    out.x, out.y, out.width, out.height = a.x, a.y, a.w, a.h
    out.distance = distance(a, height, focal, pitch)
  return msg


def main():
  step_back()
  pm, sm = messaging.PubMaster(["trafficLight"]), messaging.SubMaster(["deviceState", "extrinsicsCalibration"])
  camera = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  light, told = TrafficLight(), None
  while True:
    start = time.monotonic()
    try:
      sm.update(0)
      if sm.seen["deviceState"] and int(sm["deviceState"].thermalStatus.raw) >= TOO_HOT:
        time.sleep(2)
        continue
      if not camera.is_connected() and not camera.connect(False):
        time.sleep(1)
        continue
      buf = camera.recv()
      if buf is None:
        time.sleep(PERIOD)
        continue
      luma, chroma = planes(buf)
      found, night = lamps(luma, chroma)
      now = time.monotonic()
      light.update(found, now)
      calibration = sm["extrinsicsCalibration"]
      pitch = calibration.rpyCalib[1] if len(calibration.rpyCalib) == 3 else 0.0
      pm.send("trafficLight", message(light, night, 1000 * (now - start), focal_length(luma.shape[1]), pitch, luma.shape[0], now))
      if light.state != told:
        told = light.state
        cloudlog.info(f"traffic light: {told}, {light.lamp}")
    except Exception:
      cloudlog.exception("traffic light: begins anew")
      light = TrafficLight()
      time.sleep(1)
    time.sleep(max(PERIOD - (time.monotonic() - start), 0.05))


if __name__ == "__main__":
  main()
