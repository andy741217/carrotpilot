#!/usr/bin/env python3
"""How fast is the depth model on the Chestnut, and what does it take? By hand, parked. Needs "always offroad": only then the driving model lets go of it.

Writes nothing but RESULT, and no part of openpilot uses what it finds."""
import ctypes
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

for name, value in {"GMMU": "0", "AM_POWER_LIMIT": "100", "AM_PERF_LEVEL": "high"}.items():  # as modeld has it
  os.environ[name] = value

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [p for p in (str(ROOT), str(ROOT / "tinygrad_repo")) if p not in sys.path]

MODEL = Path(__file__).resolve().parent / "depth" / "depth_small_294x518.pkl"
RESULT = Path("/data/media/0/ev6_depth_speed.txt")
RUNS, LONG = 100, 30.0   # times, s
HOT = 95                 # degC, stop there
FRAME = 50.0             # ms for one picture of the camera
DRIVING = 26.0           # ms of it that the driving model takes (rlog of 2027-01-01)


def driving_model_runs() -> bool:
  return subprocess.run(["pgrep", "-f", "modeld_v2/modeld|modeld_v2.modeld|modeld.modeld"], stdout=subprocess.DEVNULL).returncode == 0


def problem(params) -> str | None:
  """Why it must not begin"""
  if not params.get_bool("OffroadMode") or not params.get_bool("IsOffroad"):
    return "還沒進入強制離線（always offroad）。請在 C4 的設定裡滑動開啟，等 10 秒再跑一次。"
  if driving_model_runs():
    return "駕駛模型還在執行，等 10 秒再跑一次。"
  if not MODEL.is_file() or MODEL.stat().st_size < 1e6:
    return "模型檔不完整。請先把 openpilot 更新到最新再試。"
  return None


def guard(params):
  """openpilot wants to start: let go of the Chestnut at once"""
  def watch():
    while True:
      time.sleep(0.5)
      if not params.get_bool("IsOffroad") or not params.get_bool("OffroadMode"):
        print("\nopenpilot 要啟動了，測試中止。", flush=True)
        os._exit(1)
  threading.Thread(target=watch, daemon=True).start()


def metrics(device) -> dict:
  """As ChestnutGpuState in modeld.py"""
  try:
    smu = device.iface.dev_impl.smu
    kind = smu.smu_mod.SmuMetricsExternal_t
    smu._send_msg(smu.smu_mod.PPSMC_MSG_TransferTableSmu2Dram, smu.smu_mod.TABLE_SMU_METRICS, timeout=100)
    m = kind.from_buffer(bytearray(smu.adev.vram.view(smu.driver_table_paddr, ctypes.sizeof(kind))[:])).SmuMetrics
    return {"temp": m.AvgTemperature[smu.smu_mod.TEMP_HOTSPOT], "watt": m.AverageSocketPower, "use": m.AverageGfxActivity,
            "mhz": m.AverageGfxclkFrequencyPostDs}
  except Exception as e:
    return {"error": repr(e)}


def measure(say, runs=RUNS, long=LONG):
  import numpy as np
  from openpilot.sunnypilot.modeld_v2.helpers import PlainJit, read_parts
  from tinygrad import Device, Tensor

  start = time.perf_counter()
  header, blob = read_parts(str(MODEL))[0]["depth"]
  jit = PlainJit(header, blob, None, verify=False)  # the chip rounds 16 bit in its own way: compared below
  device = Device["AMD"]
  say(f"載入：{time.perf_counter() - start:.1f} 秒")

  def stored(what):
    return np.frombuffer(blob[slice(*what["data"])], dtype=np.dtype(what["dtype"])).reshape(what["shape"]).copy()
  picture, want = stored(header["check"]["inputs"][0][1]), stored(header["check"]["outputs"][0])

  def once():
    a = time.perf_counter()
    image = Tensor(picture, device="AMD").realize()
    device.synchronize()
    b = time.perf_counter()
    out = jit(image=image)
    device.synchronize()
    c = time.perf_counter()
    depth = out.numpy()
    return depth, (b - a) * 1e3, (c - b) * 1e3, (time.perf_counter() - c) * 1e3

  first, *_ = once()
  off = float(np.abs(first - want)[want > 0.3].mean() / want[want > 0.3].mean()) * 100
  say(f"結果和電腦上的差：{off:.2f}%（{'正常' if off < 2.0 else '不正常，以下的速度不能參考'}）")
  times = np.array([once()[1:] for _ in range(runs)])
  for i, text in enumerate(("送圖片進去", "計算", "取回結果")):
    say(f"{text}：一般 {np.median(times[:, i]):.1f} ms，最慢的 5% {np.quantile(times[:, i], 0.95):.1f} ms")
  whole = float(np.quantile(times[:, 1], 0.95))
  say(f"和駕駛模型加起來：約 {DRIVING + whole:.0f} ms，一張畫面只有 {FRAME:.0f} ms")

  begin, n, seen = time.perf_counter(), 0, []
  while time.perf_counter() - begin < long:
    once()
    n += 1
    if not seen or time.perf_counter() - seen[-1][0] > 2.0:
      seen.append((time.perf_counter(), metrics(device)))
      if seen[-1][1].get("temp", 0) >= HOT:
        say(f"太熱（{seen[-1][1]['temp']} 度），提早停")
        break
  say(f"連續跑 {time.perf_counter() - begin:.0f} 秒：每秒 {n / (time.perf_counter() - begin):.1f} 張")
  good = [m for _, m in seen if "error" not in m]
  if good:
    say(f"最高 {max(m['temp'] for m in good)} 度、{max(m['watt'] for m in good)} W，使用率 {max(m['use'] for m in good)}%，{good[-1]['mhz']} MHz")
  elif seen:
    say(f"溫度和耗電讀不到：{seen[-1][1]['error']}")


def main() -> int:
  from openpilot.common.params import Params
  params = Params()
  print("深度模型測速，約 1 到 2 分鐘。只在停車時做，不會動車。\n\n先確認：\n 1. 掛 P 檔，車子不熄火\n 2. C4 設定裡已經開啟「強制離線（always offroad）」\n")
  if (why := problem(params)) is not None:
    print(why)
    return 1
  if input("好了就打 y 再按 Enter：").strip().lower() != "y":
    return 1
  guard(params)
  lines = []

  def say(text):
    print(text, flush=True)
    lines.append(text)
  ok = True
  try:
    measure(say)
  except Exception as e:
    ok = False
    say(f"失敗：{e!r}")
  try:
    RESULT.write_text("\n".join(lines) + "\n")
    print(f"\n結果也存在 {RESULT}，截圖或傳檔給我都可以。")
  except OSError:
    print("\n請把上面的結果截圖給我。")
  print("測完請到 C4 設定關掉「強制離線」，openpilot 才會啟動。")
  return 0 if ok else 1


if __name__ == "__main__":
  sys.exit(main())
