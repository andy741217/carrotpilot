#!/usr/bin/env python3
"""List every curve slowdown (Smart Cruise Vision) found in the C4's rlogs. Read-only for the logs.

  python3 curve_report.py             latest drive
  python3 curve_report.py --drives 3  latest three drives
"""
import argparse
import csv
import glob
import os
import sys
from collections import Counter, deque
from datetime import datetime, timedelta, timezone

sys.path[:0] = ["/data/openpilot", "/data/openpilot/opendbc_repo", "/data/openpilot/msgq_repo"]
import zstandard
from openpilot.cereal import log

ACTIVE = ("entering", "turning", "leaving")
PAD = 3.0        # s of context saved around each curve in the csv
MERGE_GAP = 1.0  # s, shorter breaks belong to the same curve
COLS = ["curve", "time", "t", "state", "v_kph", "v_cruise_kph", "a_ego", "curve_v_target_kph", "curve_a", "total_a", "lat_now", "lat_pred",
        "source", "lead", "lead_dist", "brake", "gas", "steer_deg", "left_blinker", "right_blinker"]


def find_drives(root):
  drives = {}
  for path in glob.glob(os.path.join(root, "*", "rlog*")):
    name = os.path.basename(os.path.dirname(path))
    route, _, seg = name.rpartition("--")
    if route and seg.isdigit() and not path.endswith(".lock"):
      drives.setdefault(route, {})[int(seg)] = path
  return sorted(drives.items(), key=lambda d: max(os.path.getmtime(p) for p in d[1].values()))


def read_events(path):
  data = bytearray()
  with open(path, "rb") as f:
    try:
      if path.endswith(".zst"):
        with zstandard.ZstdDecompressor().stream_reader(f, read_across_frames=True) as r:
          while chunk := r.read(1 << 20):
            data += chunk
      else:
        data += f.read()
    except zstandard.ZstdError:
      pass  # cut-off file, keep what was readable
  try:
    yield from log.Event.read_multiple_bytes(bytes(data))
  except Exception as e:
    print(f"  {os.path.basename(os.path.dirname(path))}: stopped early ({type(e).__name__})", file=sys.stderr)


def samples(segments):
  s = {"v": 0., "vc": 0., "a": 0., "brake": False, "gas": False, "steer": 0., "l": False, "r": False,
       "total": 0., "src": "", "lead": False, "dist": 0., "off": None}
  for seg in sorted(segments):
    for e in read_events(segments[seg]):
      try:
        w = e.which()
      except Exception:
        continue  # newer event type
      if w == "carState":
        c = e.carState
        s.update(v=c.vEgo * 3.6, vc=c.vCruise, a=c.aEgo, brake=c.brakePressed, gas=c.gasPressed, steer=c.steeringAngleDeg,
                 l=c.leftBlinker, r=c.rightBlinker)
      elif w == "longitudinalPlan":
        s.update(total=e.longitudinalPlan.aTarget, src=str(e.longitudinalPlan.longitudinalPlanSource))
      elif w == "radarState":
        lead = e.radarState.leadOne
        s.update(lead=lead.present, dist=lead.dRel if lead.present else 0.)
      elif w == "clocks":
        s["off"] = e.clocks.wallTimeNanos - e.logMonoTime
      elif w == "initData" and s["off"] is None:
        s["off"] = e.initData.wallTimeNanos - e.logMonoTime
      elif w == "longitudinalPlanSP":
        vis = e.longitudinalPlanSP.smartCruiseControl.vision
        yield {"t": e.logMonoTime / 1e9, "wall": (e.logMonoTime + s["off"]) / 1e9 if s["off"] else None, "state": str(vis.state),
               "vt": vis.vTarget * 3.6, "ca": vis.aTarget, "lat": vis.currentLateralAccel, "pred": vis.maxPredictedLateralAccel, **s}


def find_curves(stream):
  """Yields (rows, active_rows) per curve, rows include PAD seconds on both sides."""
  before, cur, active, last = deque(), None, [], 0.
  for x in stream:
    on = x["state"] in ACTIVE
    if cur is not None and (x["t"] - last > PAD or (on and x["t"] - last > MERGE_GAP)):
      yield cur, active
      cur, active = None, []
    if on:
      if cur is None:
        cur = list(before)
      active.append(x)
      last = x["t"]
    if cur is not None:
      cur.append(x)
    before.append(x)
    while before and x["t"] - before[0]["t"] > PAD:
      before.popleft()
  if cur is not None:
    yield cur, active


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--drives", type=int, default=1)
  ap.add_argument("--root", default="/data/media/0/realdata")
  ap.add_argument("--out", default="/data/curve_report.csv")
  ap.add_argument("--utc-offset", type=float, default=8)
  args = ap.parse_args()

  try:
    with open("/data/params/d/IsOnroad") as f:
      if f.read(1) == "1":
        sys.exit("車子還在 Onroad，請停車熄火後再執行。")
  except OSError:
    pass
  os.nice(19)

  tz = timezone(timedelta(hours=args.utc_offset))
  clock = lambda x: datetime.fromtimestamp(x["wall"], tz).strftime("%m/%d %H:%M:%S") if x["wall"] else "?"
  drives = find_drives(args.root)[-args.drives:]
  if not drives:
    sys.exit(f"{args.root} 找不到 rlog")

  n = 0
  with open(args.out, "w", newline="") as f:
    out = csv.writer(f)
    out.writerow(COLS)
    for route, segments in drives:
      print(f"\n{route}（{len(segments)} 段，約 {len(segments)} 分鐘）", flush=True)
      for rows, act in find_curves(samples(segments)):
        if act[-1]["t"] - act[0]["t"] < 1.0:
          continue
        n += 1
        low = min(act, key=lambda x: x["total"])
        notes = [t for t, hit in (("有前車", sum(x["lead"] for x in act) > len(act) / 2), ("踩煞車", any(x["brake"] for x in rows)),
                                  ("踩油門", any(x["gas"] for x in rows)), ("左燈", any(x["l"] for x in act)), ("右燈", any(x["r"] for x in act))) if hit]
        src = Counter(x["src"] for x in act).most_common(1)[0][0]
        print(f"#{n} {clock(act[0])} {act[-1]['t'] - act[0]['t']:.0f}s | {act[0]['v']:.0f}->{min(x['v'] for x in act):.0f} km/h | "
              f"側向 {max(x['lat'] for x in act):.1f} 預測 {max(x['pred'] for x in act):.1f} | 過彎要求 {min(x['ca'] for x in act):.1f} "
              f"總減速 {low['total']:.1f}({low['src']}) | 主導 {src} | {' '.join(notes) or '-'}", flush=True)
        for x in rows:
          out.writerow([n, clock(x), f"{x['t']:.2f}", x["state"], f"{x['v']:.1f}", f"{x['vc']:.0f}", f"{x['a']:.2f}", f"{x['vt']:.1f}", f"{x['ca']:.2f}",
                        f"{x['total']:.2f}", f"{x['lat']:.2f}", f"{x['pred']:.2f}", x["src"], int(x["lead"]), f"{x['dist']:.1f}", int(x["brake"]),
                        int(x["gas"]), f"{x['steer']:.1f}", int(x["l"]), int(x["r"])])
  print(f"\n共 {n} 個彎，詳細數據：{args.out}")


if __name__ == "__main__":
  main()
