#!/usr/bin/env python3
"""Would Parallax follow a route here? Runs the model on recorded drives, on the C4 with the Chestnut. Nothing goes to the car.

It finds the junctions of a drive and shows the model the same pictures with four routes: none, straight on, left and right.
The car may be on for the Chestnut, parked. Always Offroad keeps openpilot from starting, it is off again after a reboot:
  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/parallax_replay.py --offroad
  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/parallax_replay.py --at 14:20
  cd /data/openpilot && PYTHONPATH=. python3 tools/ev6/parallax_replay.py --onroad
Without --at it takes the last drive. Times are Taiwan time. Prints no position.
"""
import argparse
import itertools
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from turn_check import TAIWAN, away, events, find_logs

VERSION = "v1"
LEAD, AFTER = 9.0, 1.0        # s of the drive before a junction, which the model needs to warm up, and after it
READ_AFTER = 0.02             # s after the end of a frame's exposure modeld reads the car's state
ROUTES = {"none": "沒給路線", "straight": "直走", "left": "左轉", "right": "右轉"}
DISTANCES = (40, 25, 12)      # m before the junction where the model is asked
CROSSING = 45.0               # degrees between our way and a crossing road
APART = 40.0                  # m between two junctions
MIN_LEVEL = 135               # mapinput.ROAD_LEVEL: streets and bigger, no driveways
TURNED = 25.0                 # degrees of the path within 10 s that count as a turn
SLOWEST = 2.0                 # m/s


def keep(kind, m):
  """Only what modeld reads: the messages themselves would keep every whole log in memory"""
  if kind == "carState":
    return SimpleNamespace(**{k: getattr(m, k) for k in ("vEgo", "gearShifter", "leftBlinker", "rightBlinker", "leftBlindspot", "rightBlindspot")})
  fields = {"controlsState": "curvature", "deviceState": "deviceType", "narrowRoadCameraState": "sensor", "driverMonitoringState": "isRHD",
            "lateralDelay": "lateralDelay"}
  if kind == "extrinsicsCalibration":
    return SimpleNamespace(rpyCalib=list(m.rpyCalib))
  value = getattr(m, fields[kind])
  return SimpleNamespace(**{fields[kind]: str(value) if kind in ("deviceState", "narrowRoadCameraState") else value})


def bend(angle) -> str:
  return "右轉" if angle > TURNED else "左轉" if angle < -TURNED else "直走"


def turned(a, b):
  """degrees from one direction to another, right positive. Vectors are (east, north)"""
  return math.degrees(math.atan2(a[1] * b[0] - a[0] * b[1], a[0] * b[0] + a[1] * b[1]))


class Drive:
  """What modeld would have read for every frame of the logs, and the way of the car."""
  def __init__(self):
    self.frames = []  # (folder, index in the video, frame id, end of exposure ns, state)
    self.fixes = []   # (s, longitude, latitude, course, speed)
    self.clock = None

  def add(self, path, read=events):
    messages, frames, wide = [], {}, {}
    try:
      for e in read(path):
        kind = e.which()
        if kind == "narrowRoadEncodeIdx":
          frames[e.narrowRoadEncodeIdx.frameId] = e.narrowRoadEncodeIdx.segmentId, e.narrowRoadEncodeIdx.timestampEof
        elif kind == "wideRoadEncodeIdx":
          wide[e.wideRoadEncodeIdx.frameId] = e.wideRoadEncodeIdx.segmentId
        elif kind == "clocks" and e.clocks.wallTimeNanos > 1.6e18:
          self.clock = e.clocks.wallTimeNanos / 1e9 - e.logMonoTime / 1e9
        elif kind in ("gpsLocation", "gpsLocationExternal"):
          gps = getattr(e, kind)
          if gps.hasFix and gps.horizontalAccuracy < 15:
            self.fixes.append((e.logMonoTime / 1e9 - 0.22, gps.longitude, gps.latitude, gps.bearingDeg, gps.speed))
        elif kind in ("carState", "controlsState", "extrinsicsCalibration", "deviceState", "narrowRoadCameraState", "driverMonitoringState", "lateralDelay"):
          messages.append((e.logMonoTime, kind, keep(kind, getattr(e, kind))))
    except Exception:  # cut off by a power loss
      pass
    messages.sort(key=lambda m: m[0])
    state, at = {}, 0
    for frame_id, (index, eof) in sorted(frames.items(), key=lambda f: f[1][1]):
      while at < len(messages) and messages[at][0] <= eof + READ_AFTER * 1e9:
        state[messages[at][1]] = messages[at][2]
        at += 1
      if frame_id in wide and {"carState", "controlsState", "extrinsicsCalibration", "deviceState", "narrowRoadCameraState"} <= state.keys():
        self.frames.append((path.parent, index, wide[frame_id], frame_id, eof, dict(state)))

  def finish(self):
    self.frames.sort(key=lambda f: f[4])
    self.fixes.sort()

  def place(self, t):
    """(longitude, latitude) at a time"""
    s, longitude, latitude = np.array([f[:3] for f in self.fixes]).T
    return float(np.interp(t, s, longitude)), float(np.interp(t, s, latitude))


def junctions(drive, roads_at, local):
  """Where bigger roads cross the way of the car: [(time, frame origin, place, our way before it, the crossing road's way, our turn there)]"""
  t = np.arange(drive.fixes[0][0] + LEAD, drive.fixes[-1][0] - 4.0, 0.5)
  found, last = [], None
  for a, b in itertools.pairwise(t):
    origin = drive.place(a)
    before, p, q, after = (local([drive.place(s)], origin)[0] for s in (a - 2.0, a, b, b + 4.0))
    way = p - before
    if np.hypot(*(q - p)) < SLOWEST * 0.5 or np.hypot(*way) < 4.0:
      continue
    if last is not None and np.hypot(*(local([last], origin)[0] - p)) < APART:
      continue
    roads = roads_at(origin)
    if roads is None:
      continue
    points, first, level = roads
    for k in np.flatnonzero(np.asarray(level) >= MIN_LEVEL):
      line = points[first[k]:first[k + 1]]
      c, d = line[:-1], np.diff(line, axis=0)
      cross = (q - p)[0] * d[:, 1] - (q - p)[1] * d[:, 0]
      with np.errstate(divide="ignore", invalid="ignore"):
        u = ((c - p)[:, 0] * d[:, 1] - (c - p)[:, 1] * d[:, 0]) / cross
        v = ((c - p)[:, 0] * (q - p)[1] - (c - p)[:, 1] * (q - p)[0]) / cross
      hit = np.flatnonzero((np.abs(cross) > 1e-9) & (u >= 0) & (u < 1) & (v >= 0) & (v <= 1))
      hit = [i for i in hit if CROSSING < abs(turned(way, d[i])) < 180 - CROSSING]
      if hit:
        i = hit[0]
        found.append((float(a + (b - a) * u[i]), origin, p + (q - p) * u[i], way / np.hypot(*way), d[i] / np.hypot(*d[i]), turned(way, after - q)))
        last = origin
        break
  return found


def route_line(kind, place, way, crossing):
  """The route's line in local meters, 150 m before the junction to 400 m after it, and its road changes"""
  out = way
  if kind != "straight":
    side = 1 if kind == "right" else -1
    out = crossing if turned(way, crossing) * side > 0 else -crossing
  line = np.array([place - 150 * way, place, place + 400 * out])
  return line, [] if kind == "straight" else [(150.0, "turn", 1 if kind == "right" else -1)]


class Video:
  """The frames of a camera file in order, as the camera's own buffers"""
  def __init__(self, path, width, height, stride, y_height, size, ffmpeg):
    self.shape = width, height, stride, y_height, size
    self.next = 0
    # no pixel format is asked for: a conversion could change the brightness range
    self.process = subprocess.Popen([ffmpeg, "-v", "error", "-f", "hevc", "-i", str(path), "-fps_mode", "passthrough", "-f", "rawvideo", "pipe:1"],
                                    stdout=subprocess.PIPE)

  def get(self, index):
    width, height, stride, y_height, size = self.shape
    count = width * height * 3 // 2
    while self.next <= index:
      raw = self.process.stdout.read(count)
      if len(raw) != count:
        raise EOFError("video ends")
      self.next += 1
    planes = np.frombuffer(raw, np.uint8)
    data = np.zeros(size, np.uint8)
    data[:stride * height].reshape(height, stride)[:, :width] = planes[:width * height].reshape(height, width)
    uv = data[stride * y_height:stride * (y_height + height // 2)].reshape(height // 2, stride)
    u, v = planes[width * height:].reshape(2, height // 2, width // 2)
    uv[:, :width:2], uv[:, 1:width:2] = u, v
    return SimpleNamespace(data=data, width=width, height=height, stride=stride)

  def close(self):
    self.process.kill()
    self.process.wait()


def replay(model, runners, frames, drive, junction, feature, videos, cameras, modeld, live):
  """Runs one junction. Returns the predictions {distance: {route: degrees}}, Big's own as "big", and the times of the frames in ms."""
  from openpilot.common.transformations.model import get_warp_matrix
  from openpilot.selfdrive.modeld.parallax.vision.side import SideStrips
  _, origin, place, _, _, _ = junction
  strips, asked, times, features = SideStrips(cameras.wide_road.intrinsics), {}, [], dict.fromkeys(ROUTES)
  model.reset_parallax()
  for runner in runners.values():
    runner.reset()
  for key in model.state_pairs:
    model.input_queues[key].assign(0).realize()
  for count, (folder, narrow, wide, frame_id, eof, state) in enumerate(frames):
    bufs = {"img": videos(folder, "fcamera.hevc", narrow), "big_img": videos(folder, "ecamera.hevc", wide)}
    rpy = np.array(state["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
    transforms = {"img": get_warp_matrix(rpy, cameras.narrow_road.intrinsics, False).astype(np.float32),
                  "big_img": get_warp_matrix(rpy, cameras.wide_road.intrinsics, True).astype(np.float32)}
    car, curvature = state["carState"], state["controlsState"].curvature
    delay = state["lateralDelay"].lateralDelay if "lateralDelay" in state else 0.3
    rhd = "driverMonitoringState" in state and state["driverMonitoringState"].isRHD
    inputs = {"desire_pulse": np.zeros(8, np.float32), "traffic_convention": np.array([not rhd, rhd], np.float32),
              "action_t": np.array([delay + .075, .875], np.float32)}
    if count % 4 == 0:
      features = {route: feature(route, junction, eof / 1e9) for route in ROUTES}
    early = {}

    def head(route, runner, bufs=bufs, rpy=rpy, car=car, curvature=curvature, frame_id=frame_id, eof=eof, early=early, features=features, rhd=rhd):
      runner.context.rhd, runner.nav = rhd, features[route]
      live.prepare_side(runner, strips, rpy, bufs["big_img"], frame_id)
      early[route] = live.parallax_begin(runner, frame_id, eof, car, curvature, True)

    start = time.perf_counter()
    first = next(iter(runners))
    outputs = model.run(bufs, transforms, inputs, lambda head=head, first=first: head(first, runners[first]))
    row, message = model.parallax_row, SimpleNamespace()
    drives = {first: live.parallax_step(runners[first], message, row, True, early[first])}
    times.append(1000 * (time.perf_counter() - start))
    for route, runner in list(runners.items())[1:]:
      head(route, runner)
      drives[route] = live.parallax_step(runner, message, row, True, early[route])
    here = local_meters(drive.place(eof / 1e9), origin)
    left = float((place - here) @ junction[3])
    for distance in DISTANCES:
      if distance not in asked and distance - 8 < left <= distance and all(drives.values()):
        asked[distance] = {route: float(runner.last_plan[-1, 5]) for route, runner in runners.items()}
        asked[distance]["big"] = float(np.degrees(outputs["plan"][0, -1, modeld.Plan.T_FROM_CURRENT_EULER][2]))
        asked[distance]["speed"] = 3.6 * car.vEgo
  return asked, times


def local_meters(spot, origin):
  from openpilot.selfdrive.navigation.route import local_meters as convert
  return convert(spot, origin)


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("root", nargs="?")
  parser.add_argument("--at", help="HH:MM, Taiwan time, the junctions within 2 minutes")
  parser.add_argument("--junctions", type=int, default=6)
  parser.add_argument("--offroad", action="store_true", help="switch Always Offroad on, only while the car stands")
  parser.add_argument("--onroad", action="store_true", help="switch it off again")
  args = parser.parse_args()

  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  from openpilot.selfdrive.modeld.helpers import chestnut_present
  from openpilot.selfdrive.modeld.parallax import download
  if args.offroad or args.onroad:
    if args.offroad and Params().get_bool("IsEngaged"):
      sys.exit("openpilot 正在控制車子，不能切換。")
    Params().put_bool("OffroadMode", args.offroad, block=True)
    print("openpilot 會停下來，等 10 秒再繼續。" if args.offroad else "已恢復，openpilot 會照常啟動。")
    print(f"Parallax 模型：{'就緒' if download.ready() else '還沒下載完成'}　Chestnut：{'有偵測到' if chestnut_present() else '沒偵測到'}")
    return
  if not Params().get_bool("IsOffroad"):
    sys.exit("openpilot 正在執行。請先加 --offroad 執行一次，等 10 秒再試。")
  if not download.ready():
    sys.exit("Parallax 模型還沒下載完成。")
  if not chestnut_present():
    sys.exit("沒偵測到 Chestnut，請確認它有電，線也接好。")
  ffmpeg = shutil.which("ffmpeg")
  if ffmpeg is None:
    import ffmpeg as package
    ffmpeg = str(Path(package.__file__).parent / "install/bin/ffmpeg")

  logs = [x for x in find_logs(args.root or Paths.log_root()) if all((x[1].parent / name).is_file() for name in ("fcamera.hevc", "ecamera.hevc"))]
  if args.at:
    hour, minute = (int(x) for x in args.at.split(":"))
    logs = [x for x in logs if away(x[0], hour * 60 + minute) <= 4]
    day = logs[-1][0] if logs else 0
    logs = [x for x in logs if day - x[0] < 3600]  # the last day that has this time
  else:
    logs = logs[-5:]
  if not logs:
    sys.exit("找不到這個時間的紀錄（需要 rlog、fcamera.hevc 和 ecamera.hevc）。")
  print(f"PARALLAX REPLAY {VERSION}，讀取 {len(logs)} 段紀錄…", flush=True)
  drive = Drive()
  for _, path in logs:
    drive.add(path)
  drive.finish()
  if len(drive.fixes) < 20 or len(drive.frames) < 300:
    sys.exit(f"紀錄不夠：GPS {len(drive.fixes)} 筆，畫面 {len(drive.frames)} 張。")

  report(args, drive, ffmpeg)


def report(args, drive, ffmpeg):
  from openpilot.common.transformations.camera import DEVICE_CAMERAS
  from openpilot.selfdrive.modeld import modeld
  from openpilot.selfdrive.modeld.parallax import live, mapinput
  from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
  from openpilot.selfdrive.modeld.parallax.heads import v4
  from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
  from openpilot.selfdrive.navigation.model_map import ModelMap, tiles_around
  from openpilot.selfdrive.navigation.renderer import MapRenderer
  from openpilot.selfdrive.navigation.tiles import open_archive
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  renderer, model_map = MapRenderer(open_archive()), ModelMap(v4.weights())
  places = [drive.place(t) for t in np.arange(drive.fixes[0][0], drive.fixes[-1][0], 5.0)]
  renderer.archive.prefetch({(renderer.zoom, x, y) for place in places for x, y in tiles_around(place, renderer.zoom)})
  # the roads of a place in the frame of that place, the same flat meters as local_meters to well below 1 %

  def roads_at(place):
    return model_map.roads_around(place, renderer.archive, renderer.zoom)

  def clock(t):
    return time.strftime("%H:%M:%S", time.gmtime(t + (drive.clock or 0) + TAIWAN))

  found = junctions(drive, roads_at, local_meters)
  if args.at:
    hour, minute = (int(x) for x in args.at.split(":"))
    found = [j for j in found if away(j[0] + (drive.clock or 0), hour * 60 + minute) <= 2]
  windows = [(j, [f for f in drive.frames if j[0] - LEAD <= f[4] / 1e9 <= j[0] + AFTER]) for j in found]
  windows = [(j, frames) for j, frames in windows if len(frames) > 0.9 * 20 * (LEAD + AFTER)][:args.junctions]
  if not windows:
    sys.exit("這段路沒找到可以測的路口。請換一個時間，或確認 C4 有網路可以載地圖。")

  state = windows[0][1][0][5]
  cameras = DEVICE_CAMERAS[(str(state["deviceState"].deviceType), str(state["narrowRoadCameraState"].sensor))]
  width, height = cameras.narrow_road.width, cameras.narrow_road.height
  stride, y_height, uv_height, _ = get_nv12_info(width, height)
  print(f"找到 {len(windows)} 個路口，載入模型（約 1 分鐘）…", flush=True)
  from tinygrad.runtime.ops_amd import AMDDevice
  AMDDevice.wait_timeout_ms = 3000
  model = modeld.ModelState(width, height, True)
  if model.parallax_runner is None:
    sys.exit("Parallax 模型載入失敗。請確認設定裡的「使用 Parallax 模型」是開的。")
  model.warmup()
  runners = {"none": model.parallax_runner} | {route: ParallaxRunner(context=V4Context(max_bridge=live.PARALLAX_MAX_BRIDGE), heads=v4.V4Head())
                                               for route in list(ROUTES)[1:]}
  opened = {}

  def videos(folder, name, index):
    key = folder, name
    if key not in opened or opened[key].next > index:
      for old in [k for k in opened if k == key or k[1] == name]:
        opened.pop(old).close()
      opened[key] = Video(folder / name, width, height, stride, y_height, stride * (y_height + uv_height), ffmpeg)
    return opened[key].get(index)

  def feature(route, junction, t):
    """As mapsd makes it, for a car that is where the GPS of the drive was"""
    if route == "none":
      return None
    _, origin, place, way, crossing, _ = junction
    spot = drive.place(t)
    here = local_meters(spot, origin)
    k = max(0, int(np.searchsorted([f[0] for f in drive.fixes], t)) - 1)
    line, changes = route_line(route, place, way, crossing)
    s = float(np.clip((here - line[0]) @ way, 0, 149))
    roads = roads_at(spot)
    if roads is None:
      return None
    made = mapinput.nav_input((0., 0.), drive.fixes[k][3], 0., roads, (line - here, s, changes, 0., 0., 0.))
    return None if made is None else mapinput.encode(model_map.params, *made)

  everything, good, total = [], 0, 0
  try:
    for n, (junction, frames) in enumerate(windows, 1):
      print(f"\n路口 {n}　{clock(junction[0])}　你當時：{bend(junction[5])}（{junction[5]:+.0f} 度）", flush=True)
      try:
        asked, times = replay(model, runners, frames, drive, junction, feature, videos, cameras, modeld, live)
      except EOFError:
        print("  影片不完整，跳過")
        continue
      everything += times[20:]
      for distance, answer in asked.items():
        words = [f"{name}→{bend(answer[route])}({answer[route]:+.0f})" for route, name in ROUTES.items()]
        print(f"  {distance:2d}公尺前 {answer['speed']:3.0f}km/h  " + "  ".join(words) + f"  原大模型→{bend(answer['big'])}({answer['big']:+.0f})", flush=True)
      if asked:
        nearest = asked[min(asked)]
        good += sum(bend(nearest[route]) == ROUTES[route] for route in ("straight", "left", "right"))
        total += 3
  finally:
    for video in opened.values():
      video.close()
  if everything:
    print(f"\n最靠近路口時，照路線走：{good}/{total}")
    print(f"每張畫面：平均 {np.mean(everything):.0f} ms，最慢 1% {np.percentile(everything, 99):.0f} ms（要低於 50）")
  print("這是停車重播，車子沒有真的照模型的意思轉，角度只能當參考。")


if __name__ == "__main__":
  os.nice(5)
  main()
