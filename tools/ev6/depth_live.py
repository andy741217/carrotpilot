#!/usr/bin/env python3
"""Could the depth model run on the Chestnut beside the driving model while we drive? A rehearsal, by hand, parked and "always offroad".

The driving model that is in use runs 20 times a second, as on the road but with an empty picture. Between its runs the depth model is worked off in
pieces. Yes or no: does the driving model get slower, and is every picture done in time? Nothing of openpilot is changed, and nothing of it uses this."""
import itertools
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import depth_speed
from depth_speed import HOT, MODEL, guard, metrics, problem

RESULT = Path("/data/media/0/ev6_depth_live.txt")
TICK = 0.050                 # s, one picture of the camera
PIECE = 13.0                 # ms, what a piece may take, with the way there and back over USB
CHUNKS = 1                   # parts in which the picture goes in and the result comes back
SECONDS = 20.0               # of each half of the rehearsal
LATEST = 42.0                # ms after the picture, by then all has to be done
SLOWER, OFTEN = 1.5, 2.0     # ms that the driving model may lose, results a second that are of use
CAMERA = 1344, 760


class Pieces:
  """The depth model, call by call, on buffers that stay where they are"""
  def __init__(self, path=MODEL):
    import numpy as np
    from openpilot.sunnypilot.modeld_v2.helpers import _allocate_buffers, _dtype, _program_uop, read_parts
    from tinygrad import Device
    from tinygrad.device import Buffer
    from tinygrad.dtype import dtypes
    from tinygrad.uop.ops import UOp
    self.np, self.Buffer, self.u8 = np, Buffer, dtypes.uint8
    header, blob = read_parts(str(path))[0]["depth"]
    buffers = _allocate_buffers(header, blob, None, {})
    bases = [UOp.from_buffer(b, _dtype(e["dtype"])) for b, e in zip(buffers, header["buffers"], strict=True)]
    spec = header["inputs"][0]
    self.device = Device["AMD"]
    self.image = Buffer("AMD", spec["numel"]).ensure_allocated()
    image = UOp.from_buffer(self.image, _dtype(spec["dtype"]))

    def argument(d):
      if "input" in d:
        return image
      base, dtype = bases[d["buffer"]], _dtype(d["dtype"])
      if d["offset"] == 0 and d["nbytes"] == header["buffers"][d["buffer"]]["nbytes"] and dtype == base.dtype:
        return base
      return (base if base.dtype.itemsize == 1 else base.bitcast(dtypes.uint8)).shrink(((d["offset"], d["offset"] + d["nbytes"]),)).bitcast(dtype)
    assert all(c["kind"] == "program" for c in header["calls"])
    self.calls = [_program_uop(c, bytes(blob[slice(*c["lib"])])).call(*[argument(a) for a in c["args"]]) for c in header["calls"]]
    self.names = [c["name"] for c in header["calls"]]
    out = header["returns"]["tensors"][0]
    self.out, self.shape = buffers[out["buffer"]].view(out["nbytes"], out["offset"]).ensure_allocated(), tuple(out["shape"])

    def stored(what):
      return np.frombuffer(blob[slice(*what["data"])], dtype=np.dtype(what["dtype"])).reshape(what["shape"]).copy()
    self.picture, self.want = stored(header["check"]["inputs"][0][1]), stored(header["check"]["outputs"][0])
    self.result = np.zeros(out["nbytes"], np.uint8)

  def piece(self, calls):
    import tinygrad.engine.jit as jit
    from tinygrad.uop.ops import Ops, UOp
    captured = jit.CapturedJit(None, jit.compile_linear(UOp(Ops.LINEAR, src=tuple(calls)), beam=0, cache=False), (), [], [], {})

    def run():
      captured([], {})
      self.device.synchronize()
    return run

  def copies(self, n=CHUNKS):
    """(steps that send the picture, steps that fetch the result)"""
    def parts(size):
      edge = [min(math.ceil(size / n / 256) * 256 * i, size) for i in range(n + 1)]
      return list(itertools.pairwise(edge))
    flat = self.picture.reshape(-1)

    def send(a, b):
      view, source = self.image.view(b - a, a).ensure_allocated(), self.Buffer("NPY", b - a, opaque=memoryview(flat[a:b]))
      return lambda: (view.copy_from(source), self.device.synchronize())

    def fetch(a, b):
      view, target = self.out.view(b - a, a).ensure_allocated(), self.Buffer("NPY", b - a, opaque=memoryview(self.result[a:b]))
      return lambda: (target.copy_from(view), self.device.synchronize())
    return [send(*p) for p in parts(flat.nbytes)], [fetch(*p) for p in parts(self.result.nbytes)]

  def off(self) -> float:
    """% that the result is off from that of the computer"""
    got, want = self.np.frombuffer(self.result, self.np.float32).reshape(self.shape), self.want
    m = want > 0.3
    return float(self.np.abs(got - want)[m].mean() / want[m].mean()) * 100


def took(step) -> float:
  a = time.perf_counter()
  step()
  return (time.perf_counter() - a) * 1e3


def pack(times, most=PIECE):
  """[(first, last + 1)] of calls in a row that stay below most ms together"""
  out, begin, total = [], 0, 0.0
  for i, t in enumerate(times):
    if i > begin and total + t > most:
      out.append((begin, i))
      begin, total = i, 0.0
    total += t
  return [*out, (begin, len(times))] if times else []


def net(times, whole):
  """(ms of each call by itself, ms that the way over USB takes). Alone, each call comes with that way: 2.3 ms for most of them (2027-01-02), while all
  together were done in 68 ms"""
  way = min(times)
  own = [max(t - way, 0.01) for t in times]
  return [t * max(whole - way, 0.01) / sum(own) for t in own], way


def halve(ranges, times, most=PIECE):
  """Those that took longer than most are cut in two"""
  out = []
  for (a, b), t in zip(ranges, times, strict=True):
    out += [(a, (a + b) // 2), ((a + b) // 2, b)] if t > most and b - a > 1 else [(a, b)]
  return out


def rehearse(drive, steps, seconds, tick=TICK, latest=LATEST):
  """drive() in every tick, and after it as many of the steps [(run, ms)] as fit: where the driving model took long, none.
  Returns (ms of drive, ms until all was done, rounds of the steps)"""
  driving, done, i, begin = [], [], 0, time.perf_counter() + tick
  for n in range(round(seconds / tick)):
    due = begin + n * tick
    time.sleep(max(due - time.perf_counter(), 0.0))
    a = min(due, time.perf_counter())
    driving.append(took(drive))
    while steps and (time.perf_counter() - a) * 1e3 + steps[i % len(steps)][1] < latest - 1.0:
      steps[i % len(steps)][0]()
      i += 1
    done.append((time.perf_counter() - a) * 1e3)
  return driving, done, i / max(len(steps), 1)


def verdict(alone, beside, done, rate) -> list[str]:
  """What speaks against it"""
  import numpy as np
  slower = float(np.quantile(beside, 0.95) - np.quantile(alone, 0.95))
  late = sum(d > LATEST for d in done)
  why = []
  if slower > SLOWER:
    why.append(f"駕駛模型變慢 {slower:.1f} ms")
  if late > len(done) * 0.005:
    why.append(f"{len(done)} 張裡有 {late} 張超過 {LATEST:.0f} ms 才做完")
  if rate < OFTEN:
    why.append(f"每秒只更新 {rate:.1f} 次")
  return why


def driving_model():
  from openpilot.sunnypilot.modeld_v2.modeld import ModelState
  model = ModelState(*CAMERA, chestnut=True)
  model.warmup()
  frames, transforms, inputs = model.adapter.get_dummy_inputs()
  return lambda: model.run(frames, transforms, inputs)


def measure(say, load=driving_model, seconds=SECONDS, rounds=5, tick=TICK):
  import numpy as np
  say("載入駕駛模型，可能要等一分鐘…")
  drive = load()
  for _ in range(rounds):
    drive()
  say("載入深度模型，並逐步量時間…")
  depth = Pieces()
  send, fetch = depth.copies()
  for step in send:
    step()
  single = [depth.piece([c]) for c in depth.calls]
  times = np.median([[took(run) for run in single] for _ in range(rounds)], axis=0)
  everything = depth.piece(depth.calls)
  whole = float(np.median([took(everything) for _ in range(rounds + 1)][1:]))
  own, way = net(list(times), whole)
  say(f"共 {len(times)} 步，一次算完 {whole:.1f} ms，USB 來回一趟 {way:.1f} ms")
  total = {name: sum(t for t, other in zip(own, depth.names, strict=True) if other == name) for name in dict.fromkeys(depth.names)}
  for name in sorted(total, key=total.get, reverse=True)[:6]:
    say(f"  {name}: {depth.names.count(name)} 次，約 {total[name]:.1f} ms")

  ranges = pack(own, PIECE - way - 1.0)
  for _ in range(3):  # until none takes longer than it may
    pieces = [depth.piece(depth.calls[a:b]) for a, b in ranges]
    for run in pieces:
      run()
    finer = halve(ranges, np.median([[took(run) for run in pieces] for _ in range(rounds)], axis=0))
    if finer == ranges:
      break
    ranges = finer
  pieces = [depth.piece(depth.calls[a:b]) for a, b in ranges]
  steps = [*send, *pieces, *fetch]
  for step in steps:
    step()
  cost = np.max([[took(step) for step in steps] for _ in range(rounds)], axis=0)
  off = depth.off()
  say(f"拆成 {len(steps)} 段，最久的一段 {cost.max():.1f} ms，全部 {cost.sum():.0f} ms，結果差 {off:.2f}%（{'正常' if off < 2.0 else '不正常'}）")

  alone, _, _ = rehearse(drive, [], seconds, tick)
  say(f"只有駕駛模型：一般 {np.median(alone):.1f} ms，最慢的 5% {np.quantile(alone, 0.95):.1f} ms，最久 {max(alone):.1f} ms")
  beside, done, turns = rehearse(drive, list(zip(steps, cost, strict=True)), seconds, tick)
  rate = turns / seconds
  say(f"加上深度模型：一般 {np.median(beside):.1f} ms，最慢的 5% {np.quantile(beside, 0.95):.1f} ms，最久 {max(beside):.1f} ms")
  say(f"每張全部做完：一般 {np.median(done):.1f} ms，最慢的 5% {np.quantile(done, 0.95):.1f} ms，最久 {max(done):.1f} ms（只有 50 ms）")
  say(f"深度模型每秒更新 {rate:.1f} 次，一次要 {1 / max(rate, 0.01):.2f} 秒")
  seen = metrics(depth.device)
  say(f"{seen['temp']} 度、{seen['watt']} W，使用率 {seen['use']}%" if "error" not in seen else f"溫度和耗電讀不到：{seen['error']}")
  why = verdict(alone, beside, done, rate) + (["結果不正常"] if off >= 2.0 else []) + (["太熱"] if seen.get("temp", 0) >= HOT else [])
  say("\n結論：" + ("可以繼續往即時使用做" if not why else "目前不行，" + "；".join(why)))


def main() -> int:
  from openpilot.common.params import Params
  params = Params()
  print("即時彩排：駕駛模型和深度模型一起跑，約 2 到 3 分鐘。只在停車時做，不會動車。\n\n先確認：")
  print(" 1. 掛 P 檔，車子不熄火\n 2. C4 設定裡已經開啟「強制離線（always offroad）」\n")
  if (why := problem(params)) is not None:
    print(why)
    return 1
  if input("好了就打 y 再按 Enter：").strip().lower() != "y":
    return 1
  guard(params)
  lines, ok = [], True

  def say(text):
    print(text, flush=True)
    lines.append(text)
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
  print("測完請到 C4 設定關掉「強制離線」，openpilot 才會啟動。", flush=True)
  os._exit(0 if ok else 1)  # the models have threads of their own


if __name__ == "__main__":
  assert depth_speed
  sys.exit(main())
