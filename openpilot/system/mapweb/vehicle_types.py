#!/usr/bin/env python3
"""EXPERIMENT: which vehicles on the "視覺" page are cars, scooters, or trucks and buses, seen in the picture of the C4's road camera.

Only for the picture on the phone. Nothing that drives the car reads it, no message is sent, and it is off until the driver switches it on.

Three parts:
- `Recogniser` lives in server.py. It loads the net once while the car is off, and starts the second part only while a phone shows the page.
- `main` is that second part, a process of its own: YOLOX-tiny on one of the small cores, with the lowest priority there is, two pictures a
  second at most and never busy more than 40 % of the time. It says on its standard output what it sees, and it ends with the server.
- `Kinds` gives what was seen to the vehicles of the radar, and the widths that the car's own camera measures at night (stock_camera.py), which is
  always on. A vehicle does not change its kind, so it is remembered: a few pictures are enough.

The net: YOLOX-tiny 0.1.1rc0 (Megvii, Apache 2.0). It runs in onnxruntime (Microsoft, MIT). Neither is part of this repository: they come from
their own release pages, and are used only when their SHA-256 is right. Checked by hand:
  cd /data/openpilot && PYTHONPATH=. python3 openpilot/system/mapweb/vehicle_types.py check
"""
import hashlib
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
import zipfile
from collections import deque
from pathlib import Path

SWITCH = Path("/data/ev6_vehicle_types")  # there: switched on
FOLDER = Path(os.environ.get("VEHICLE_TYPES_DIR", "/data/media/0/vehicle_types"))
RUNTIME = "onnxruntime-1.24.1"
WHEEL = "https://files.pythonhosted.org/packages/21/60/004401cd86525101ad8aa9eec301327426555d7a77fac89fd991c3c7aae6/" + \
        "onnxruntime-1.24.1-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl"
FILES = {
  "yolox_tiny.onnx": ("https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx", 20219662,
                      "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7"),
  RUNTIME + ".whl": (WHEEL, 15016224, "780add442ce2d4175fafb6f3102cdc94243acffa3ab16eacc03dd627cc7b1b54"),
}
SPARE = 1024 ** 3        # bytes that stay free for the drives
SIZE = 416               # pixels, the net's picture
PERIOD, BUSY = 0.5, 0.4  # s between two pictures at least, and the share of the time that may go into them
SURE = 0.4               # confidence that counts
NAMES = {1: "scooter", 2: "car", 3: "scooter", 5: "large", 7: "large"}  # of COCO: bicycle, car, motorcycle, bus, truck
CAMERA_BACK = 1.52       # m from the front bumper to the C4
HEIGHT = 1.22            # m, of the camera when the calibration does not say
WIDTHS = {"scooter": (0.3, 2.3), "car": (1.1, 6.0), "large": (1.7, 13.0)}  # m that a box can be wide, also seen from the side
SMALL_CORES = (0, 1, 2, 3)
TOO_FULL = 88            # % of memory
# From the angles of the car's own camera (stock_camera.py), m. Two nights: scooters 0.5 to 0.8, cars 1.5 to 2.1, one at 2.25. In between is undecided
MEASURED = {"scooter": (0.3, 1.1), "car": (1.4, 2.3), "large": (2.35, 3.2)}
TIMES = {"scooter": 10, "car": 10, "large": 25}  # measurements, 25 a second at most, of which AGREE have to say the same
AGREE, REMEMBERED = 0.8, 40
SIDEWAYS = 20.0, 0.06    # m and angle: nearer than this and beside our way, the side of a car makes it wide. It does not count as large


# ---- Part 1: the vehicles of the radar and what was seen ----
class Target:
  def __init__(self, d, lat, t):
    self.d, self.lat, self.speed, self.t = d, lat, 0.0, t
    self.scores, self.picture = {}, None
    self.widths, self.measured = deque(maxlen=REMEMBERED), None

  @property
  def kind(self):
    return self.picture or self.measured

  def measure(self, width):
    """The kind stays until enough measurements say something else"""
    behind = self.d > SIDEWAYS[0] or abs(self.lat) < SIDEWAYS[1] * self.d  # we look at its back or front
    self.widths.append((width, behind))
    for kind, (low, high) in MEASURED.items():
      last = [low < w < high for w, b in self.widths if b or kind != "large"][-TIMES[kind]:]
      if len(last) == TIMES[kind] and sum(last) >= AGREE * len(last) and low < width < high and (behind or kind != "large"):
        self.measured = kind

  def see(self, kind, confidence):
    self.scores = {k: 0.8 * s for k, s in self.scores.items()}
    self.scores[kind] = self.scores.get(kind, 0.0) + confidence
    best = max(self.scores, key=self.scores.get)
    others = sum(s for k, s in self.scores.items() if k != best)
    if self.scores[best] > 1.0 and self.scores[best] > 1.5 * others:  # never after one picture alone
      self.picture = best


class Kinds:
  KEEP = 1.5     # s that a vehicle the radar lost is remembered
  LENGTH, BESIDE = 7.0, 12.0  # m: beside us another radar takes over, and that one sees the other end of the vehicle
  HISTORY = 4.0  # s, a picture is older than its answer

  def __init__(self):
    self.targets, self.history = [], deque()

  def update(self, vehicles, now):
    """vehicles: (forward from the bumper, left, ...), 20 times a second. Returns the kind of each, None when it is not known"""
    self.targets, pairs = [x for x in self.targets if 0 <= now - x.t < self.KEEP], []
    for i, (d, lat, *_) in enumerate(vehicles):
      for j, x in enumerate(self.targets):
        dt = now - x.t
        gap, side = abs(x.d + x.speed * dt - d), abs(x.lat - lat)
        if gap < 4 and side < 1.2:
          pairs.append((gap + 2 * side, i, j))
        elif gap < self.LENGTH and side < 1.4 and -self.BESIDE < d < self.BESIDE:
          pairs.append((100 + gap + 2 * side, i, j))  # after all others
    mine, taken = {}, set()
    for _, i, j in sorted(pairs):
      if i not in mine and j not in taken:
        mine[i] = self.targets[j]
        taken.add(j)
    for i, (d, lat, *_) in enumerate(vehicles):
      x = mine.get(i)
      if x is None:
        x = mine[i] = Target(d, lat, now)
        self.targets.append(x)
      elif now > x.t:
        x.speed += 0.2 * (min(max((d - x.d) / (now - x.t), -70.0), 70.0) - x.speed)
      x.d, x.lat, x.t = d, lat, now
    order = [mine[i] for i in range(len(vehicles))]
    self.history.append((now, [(x.d, x.lat, x) for x in order]))
    while self.history and not 0 <= now - self.history[0][0] < self.HISTORY:
      self.history.popleft()
    return self.now()

  def now(self):
    """The kinds of the vehicles of the last update"""
    return [x.kind for _, _, x in self.history[-1][1]] if self.history else []

  def measure(self, widths):
    """The widths in m, or None, of the vehicles of the last update"""
    for (_, _, x), width in zip(self.history[-1][1], widths, strict=True):
      if width is not None:
        x.measure(width)

  def forget_pictures(self):
    for x in self.targets:
      x.scores, x.picture = {}, None

  def result(self, t, boxes):
    """boxes: [kind, confidence, left edge, right edge, distance on the ground], degrees to the right and m from the camera, at the time t"""
    if not self.history:
      return
    at, vehicles = min(self.history, key=lambda h: abs(h[0] - t))
    if abs(at - t) > 0.15:
      return
    pairs = []
    for i, (d, lat, _) in enumerate(vehicles):
      if d < 1.0:
        continue
      away = math.hypot(d + CAMERA_BACK, lat)
      angle = math.degrees(math.atan2(-lat, d + CAMERA_BACK))
      for j, (kind, _confidence, left, right, ground) in enumerate(boxes):
        if not left - 1.0 < angle < right + 1.0:
          continue
        width = 2 * away * math.tan(math.radians(right - left) / 2)
        off = abs(math.log(ground / away)) if ground else 0.3  # unknown when the box reaches the lower edge of the picture
        if off < 0.45 and WIDTHS[kind][0] < width < WIDTHS[kind][1]:
          pairs.append((2 * off + abs(angle - (left + right) / 2) / max(right - left, 1.0), i, j))
    cars, seen = set(), set()
    for _, i, j in sorted(pairs):
      if i not in cars and j not in seen:
        cars.add(i)
        seen.add(j)
        vehicles[i][2].see(boxes[j][0], boxes[j][1])


# ---- Part 2: the process that looks at the camera ----
def sample(plane, x0, y0, width, height, out_w, out_h):
  """A part of the picture in another size, bilinear"""
  import numpy as np

  def places(start, size, out, limit):
    p = np.clip(start + (np.arange(out) + 0.5) * size / out - 0.5, 0, limit - 1.001)
    i = p.astype(np.int32)
    return i, (p - i).astype(np.float32)
  y, fy = places(y0, height, out_h, plane.shape[0])
  x, fx = places(x0, width, out_w, plane.shape[1])
  fy = fy.reshape(-1, *[1] * (plane.ndim - 1))
  fx = fx.reshape(1, -1, *[1] * (plane.ndim - 2))
  rows = plane[y] * (1 - fy) + plane[y + 1] * fy
  return rows[:, x] * (1 - fx) + rows[:, x + 1] * fx


def picture(luma, chroma, view):
  """The net's picture [1, 3, SIZE, SIZE], blue first, of the part (x, y, width, height), and how many of its pixels are one of the camera"""
  import numpy as np
  x, y, w, h = view
  scale = min(SIZE / w, SIZE / h)
  ow, oh = round(w * scale), round(h * scale)
  if scale < 0.5:  # the mean of 2 x 2 first, or thin things fall between the samples
    a = luma[:luma.shape[0] // 2 * 2, :luma.shape[1] // 2 * 2].astype(np.float32)
    grey = sample((a[::2, ::2] + a[1::2, ::2] + a[::2, 1::2] + a[1::2, 1::2]) / 4, x / 2, y / 2, w / 2, h / 2, ow, oh)
  else:
    grey = sample(luma, x, y, w, h, ow, oh)
  uv = sample(chroma, x / 2, y / 2, w / 2, h / 2, ow, oh) - 128
  u, v = uv[..., 0], uv[..., 1]
  out = np.full((1, 3, SIZE, SIZE), 114, np.float32)
  for i, c in enumerate((grey + 1.772 * u, grey - 0.344 * u - 0.714 * v, grey + 1.402 * v)):
    out[0, i, :oh, :ow] = np.clip(c, 0, 255)
  return out, scale


def views(width, height, horizon):
  """The whole picture, and in turn with it the middle at the horizon, twice as large, for what is far away"""
  side = width // 2
  return (0, 0, width, height), (width // 4, int(min(max(horizon - side * 0.45, 0), height - min(side, height))), side, min(side, height))


def decode(out, view, scale):
  """The boxes [kind, confidence, x0, y0, x1, y1] in pixels of the camera. One box for one thing, whatever its kind"""
  import numpy as np
  grid, step = [], []
  for s in (8, 16, 32):
    y, x = np.mgrid[:SIZE // s, :SIZE // s]
    grid.append(np.stack((x, y), 2).reshape(-1, 2))
    step.append(np.full((len(grid[-1]), 1), s))
  grid, step = np.concatenate(grid), np.concatenate(step)
  scores = out[:, 4:5] * out[:, 5:]
  best, value = scores.argmax(1), scores.max(1)
  keep = (value > SURE) & np.isin(best, list(NAMES))
  middle, size = (out[keep, :2] + grid[keep]) * step[keep], np.exp(np.minimum(out[keep, 2:4], 8)) * step[keep]
  low, high = middle - size / 2, middle + size / 2
  found, best, value = [], best[keep], value[keep]
  for i in np.argsort(-value):
    for f in found:
      shared = np.prod(np.clip(np.minimum(high[i], high[f]) - np.maximum(low[i], low[f]), 0, None))
      if shared > 0.5 * (np.prod(high[i] - low[i]) + np.prod(high[f] - low[f]) - shared):
        break
    else:
      found.append(i)
  x, y, w, h = view
  return [[NAMES[int(best[i])], float(value[i]), *(float(min(max(p / scale, 0), m)) + o for p, m, o in
           ((low[i][0], w, x), (low[i][1], h, y), (high[i][0], w, x), (high[i][1], h, y)))] for i in found]


def to_road(boxes, view, width, height, focal, pitch, yaw, up=HEIGHT):
  """[kind, confidence, left, right, distance]. A box cut off at the side of its view says nothing about the kind and is left out"""
  out = []
  horizon = -math.tan(pitch)
  for kind, confidence, x0, _, x1, y1 in boxes:
    if x0 < view[0] + 3 or x1 > view[0] + view[2] - 3:
      continue
    left, right = (math.degrees(math.atan((x - width / 2) / focal) - yaw) for x in (x0, x1))
    down = (y1 - height / 2) / focal - horizon
    ground = None if y1 > view[1] + view[3] - 4 else up / down if down > up / 150 else 150.0
    out.append([kind, round(confidence, 2), round(left, 2), round(right, 2), ground and round(ground, 1)])
  return out


def focal_length(width):
  return 1522.0 * 3 / 4 if width == 1344 else 2648.0 * width / 1928


class Net:
  def __init__(self, folder=FOLDER):
    if (folder / RUNTIME).is_dir():
      sys.path.insert(0, str(folder / RUNTIME))
    import onnxruntime
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    options.enable_cpu_mem_arena = False
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    self.session = onnxruntime.InferenceSession(str(folder / "yolox_tiny.onnx"), options, providers=["CPUExecutionProvider"])
    self.name = self.session.get_inputs()[0].name

  def look(self, luma, chroma, view):
    data, scale = picture(luma, chroma, view)
    return decode(self.session.run(None, {self.name: data})[0][0], view, scale)


def step_back():
  """Behind everything else on the C4, and the first to go when the memory runs out"""
  for f in (lambda: os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0)), lambda: os.nice(19), lambda: os.sched_setaffinity(0, SMALL_CORES),
            lambda: Path("/proc/self/oom_score_adj").write_text("1000")):
    try:
      f()
    except (OSError, AttributeError):
      pass


def planes(buf):
  import numpy as np
  data = np.frombuffer(buf.data, np.uint8)
  w, h, stride = buf.width, buf.height, buf.stride
  luma = data[:stride * h].reshape(h, stride)[:, :w]
  chroma = data[buf.uv_offset:buf.uv_offset + stride * (h // 2)].reshape(h // 2, stride)[:, :w].reshape(h // 2, w // 2, 2)
  return luma.copy(), chroma.copy()  # the camera writes into it again


def main():
  step_back()
  threading.Thread(target=lambda: (sys.stdin.buffer.read(), os._exit(0)), daemon=True).start()  # the server is gone

  def say(**values):
    print(json.dumps(values), flush=True)
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal import messaging
  from openpilot.cereal.visionipc import VisionStreamType
  sm = messaging.SubMaster(["deviceState", "extrinsicsCalibration"])
  camera = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  net, turn = Net(), 0
  while True:
    sm.update(0)
    device, calibration = sm["deviceState"], sm["extrinsicsCalibration"]
    if sm.seen["deviceState"] and (device.memoryUsagePercent > TOO_FULL or int(device.thermalStatus.raw) >= 2):
      say(pause="記憶體快滿" if device.memoryUsagePercent > TOO_FULL else "C4 太熱")
      time.sleep(5)
      continue
    if not camera.is_connected() and not camera.connect(False):
      time.sleep(1)
      continue
    buf = camera.recv()
    if buf is None or len(calibration.rpyCalib) != 3:
      time.sleep(0.2)
      continue
    t, cpu = time.monotonic(), time.thread_time()
    luma, chroma = planes(buf)
    height, width = luma.shape
    _, pitch, yaw = calibration.rpyCalib
    up = calibration.height[0] if len(calibration.height) and 0.8 < calibration.height[0] < 2.0 else HEIGHT
    focal = focal_length(width)
    view = views(width, height, height / 2 - focal * math.tan(pitch))[turn]
    turn = 1 - turn
    boxes = to_road(net.look(luma, chroma, view), view, width, height, focal, pitch, yaw, up)
    took = time.monotonic() - t
    say(t=t, ms=round(1000 * took), cpu=round(1000 * (time.thread_time() - cpu)), boxes=boxes)
    time.sleep(max(PERIOD - took, took * (1 / BUSY - 1)))


# ---- Part 3: in the server ----
def ready(folder=FOLDER) -> bool:
  try:
    return (folder / "yolox_tiny.onnx").stat().st_size == FILES["yolox_tiny.onnx"][1] and (folder / RUNTIME / "complete").exists()
  except OSError:
    return False


def fetch(folder, name, show, allowed):
  url, size, digest = FILES[name]
  part = folder / (name + ".part")
  sha, have = hashlib.sha256(), 0
  with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "openpilot"}), timeout=30) as response, open(part, "wb") as f:
    while data := response.read(256 * 1024):
      if not allowed():
        raise OSError("等待熄火和 Wi-Fi")
      have += len(data)
      if have > size:
        raise OSError("檔案大小不對")
      sha.update(data)
      f.write(data)
      show(have)
    f.flush()
    os.fsync(f.fileno())
  if have != size or sha.hexdigest() != digest:
    part.unlink()
    raise OSError("檔案核對失敗")
  os.replace(part, folder / name)


def load(show=lambda text: None, allowed=lambda: True, folder=FOLDER):
  """Raises OSError when it did not work. Everything is on the disk before it gets the name under which it is used"""
  if ready(folder):
    return
  if platform.machine() != "aarch64" or sys.version_info[:2] != (3, 12):
    raise OSError("這台裝置不支援")
  folder.mkdir(parents=True, exist_ok=True)
  if shutil.disk_usage(folder).free < SPARE:
    raise OSError("空間不足")
  total, before = sum(size for _, size, _ in FILES.values()), 0
  for name, (_, size, _) in FILES.items():
    if not (folder / name).exists() and not (name == RUNTIME + ".whl" and (folder / RUNTIME / "complete").exists()):
      fetch(folder, name, lambda have, before=before: show(f"下載中 {100 * (before + have) // total}%"), allowed)
    before += size
  unpack(folder)


def unpack(folder):
  new, wheel = folder / (RUNTIME + ".new"), folder / (RUNTIME + ".whl")
  shutil.rmtree(new, ignore_errors=True)
  with zipfile.ZipFile(wheel) as z:
    for name in z.namelist():  # the rest is for making and changing nets
      if name.startswith("onnxruntime/capi/") or name in ("onnxruntime/__init__.py", "onnxruntime/LICENSE", "onnxruntime/ThirdPartyNotices.txt"):
        z.extract(name, new)
  os.sync()
  (new / "complete").touch()
  shutil.rmtree(folder / RUNTIME, ignore_errors=True)
  os.replace(new, folder / RUNTIME)
  wheel.unlink()
  os.sync()


class Recogniser:
  """Starts and ends the process. `watched`: does a phone show the page, `driving`: is the car on, `online`: Wi-Fi that costs nothing"""
  LINGER = 20.0  # s that the process stays when nobody looks any more
  TRIES = 3      # starts in one drive

  def __init__(self, watched, driving, online, log=lambda message: None, command=None):
    self.watched, self.driving, self.online, self.log = watched, driving, online, log
    self.command = command or [sys.executable, "-m", "openpilot.system.mapweb.vehicle_types"]
    self.on, self.status = SWITCH.exists(), ""
    self.results, self.process, self.started, self.seen = deque(maxlen=10), None, 0, -1e9
    threading.Thread(target=self._run, daemon=True).start()

  def switch(self, on):
    if on:
      SWITCH.write_text("1\n")
    else:
      SWITCH.unlink(missing_ok=True)
    self.on, self.started = on, 0

  def show(self):
    return {"on": self.on, "status": self.status if self.on else ""}

  def _run(self):
    wait = 0.0
    while True:
      try:
        wait = self.step(time.monotonic())
      except Exception as e:  # the map goes on without it
        self.status = str(e)[:60] if type(e) is OSError else type(e).__name__
        self.log(f"vehicle types: {e!r}")
        wait = 30.0
      deadline, on = time.monotonic() + wait, self.on
      while time.monotonic() < deadline and self.on == on:
        time.sleep(0.5)

  def step(self, now) -> float:
    """Returns the seconds until the next one"""
    driving = self.driving()
    if self.watched():
      self.seen = now
    if not driving:
      self.started = 0
    wanted = self.on and driving and now - self.seen < self.LINGER and ready()
    if self.process is not None and (not wanted or self.process.poll() is not None):
      if wanted:
        self.status = "辨識程式停了"
        self.log(f"vehicle types: ended with {self.process.returncode}")
      self.close()
      return 5.0 if wanted else 0.5
    if not self.on or self.process is not None:
      return 0.5
    if not ready():
      if driving or not self.online():
        self.status = "等待熄火和 Wi-Fi 下載（35 MB）"
        return 3.0
      load(lambda text: setattr(self, "status", text), lambda: self.on and not self.driving() and self.online())
      return 0.5
    if not wanted:
      self.status = "準備好了"
    elif self.started >= self.TRIES:
      self.status = "辨識程式開不起來"
    else:
      self.started += 1
      self.status = "啟動中"
      self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
      threading.Thread(target=self._read, args=(self.process,), daemon=True).start()
    return 0.5

  def _read(self, process):
    for line in process.stdout:
      if process is not self.process:
        return
      try:
        message = json.loads(line)
        if "pause" in message:
          self.status = "暫停：" + message["pause"]
        else:
          self.results.append((message["t"], message["boxes"]))
          self.status = f"辨識中，每張 {message['ms'] / 1000:.1f} 秒"
      except (ValueError, KeyError, TypeError):
        pass

  def close(self):
    process, self.process = self.process, None
    process.stdin.close()  # it ends by itself
    try:
      process.wait(2)
    except subprocess.TimeoutExpired:
      process.kill()
      process.wait()
    self.results.clear()


def check():
  """By hand, with the car off: loads what is missing, then measures how long one picture takes under the same conditions as on the road"""
  import numpy as np
  load(lambda text: print(f"\r{text}    ", end="", flush=True))
  step_back()
  net, rng, times = Net(), np.random.default_rng(0), []
  luma, chroma = rng.integers(0, 255, (760, 1344), np.uint8), rng.integers(0, 255, (380, 672, 2), np.uint8)
  for i in range(12):
    t, cpu = time.monotonic(), time.thread_time()
    net.look(luma, chroma, views(1344, 760, 380)[i % 2])
    times.append((time.monotonic() - t, time.thread_time() - cpu))
    time.sleep(0.5)
  wall, cpu = (sorted(1000 * x[k] for x in times[2:]) for k in (0, 1))
  memory = next((x.split()[1] for x in Path("/proc/self/status").read_text().splitlines() if x.startswith("VmRSS")), "0")
  print(f"\n每張 {wall[len(wall) // 2]:.0f} ms，最慢 {wall[-1]:.0f} ms，CPU {cpu[len(cpu) // 2]:.0f} ms，記憶體 {int(memory) // 1024} MB")


if __name__ == "__main__":
  check() if sys.argv[1:] == ["check"] else main()
