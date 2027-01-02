"""Index real selfdriveState alerts by recorded segment. No control or upload."""
import argparse
import re
import threading
from collections import Counter
from datetime import datetime, timedelta, timezone
from pathlib import Path
from zipfile import ZipFile

TZ = timezone(timedelta(hours=8))
LOCK = threading.Lock()
SEG = re.compile(r"([A-Za-z0-9_.:-]+)--([0-9]+)")


def read(path):
  import zstandard
  from openpilot.cereal import log
  with path.open("rb") as f:
    compressed = f.read(4) == b"\x28\xb5\x2f\xfd"
    f.seek(0)
    stream = zstandard.ZstdDecompressor().stream_reader(f, read_across_frames=True) if compressed else f
    # Cap memory even for damaged files. Each Cap'n Proto message has a segment table.
    import struct
    with stream:
      while head := stream.read(8):
        n, first = struct.unpack("<II", head)
        if n >= 512:
          raise ValueError("invalid segment table")
        table = stream.read(8*((n+1)//2))
        words = first + sum(struct.unpack_from(f"<{n}I", table))
        if words > 2**20:
          raise ValueError("oversize message")
        data = stream.read(8*words)
        if len(data) != 8*words:
          raise EOFError()
        with log.Event.from_bytes(head + table + data) as event:
          yield event


def scan(root, limit=120, full=False, allowed=lambda: True, reader=read, route_filter=None):
  folders = []
  for p in Path(root).iterdir():
    match = SEG.fullmatch(p.name)
    if match and (route_filter is None or match[1] == route_filter) and not p.is_symlink() and p.is_dir():
      try:
        folders.append((p.stat().st_mtime_ns, match[1], int(match[2]), p))
      except FileNotFoundError:
        continue
  folders = sorted(sorted(folders, reverse=True)[:limit], key=lambda a: a[1:3])
  rows, files, issues = [], {}, []
  active = previous = None
  for _, route, num, folder in folders:
    if not allowed():
      raise InterruptedError()
    if previous != (route, num-1):
      active = None
    previous = route, num
    def find(prefix):
      return next((f for ext in (".zst", "") if not (f := folder/(prefix+ext)).is_symlink() and f.is_file()), None)
    raw, quick = find("rlog"), find("qlog")
    files[folder.name] = raw
    path = raw if full else quick
    if not path:
      issues.append(folder.name + (" 缺 rlog" if full else " 缺 qlog，請用完整掃描"))
      active = None
      continue
    offset = None
    start = len(rows)
    seen = False
    try:
      for i, e in enumerate(reader(path)):
        if not i % 500 and not allowed():
          raise InterruptedError()
        kind = e.which()
        if kind == "clocks" and e.clocks.wallTimeNanos > 1600000000000000000:
          offset = (e.clocks.wallTimeNanos-e.logMonoTime)/1e9
        if kind != "selfdriveState" or not e.valid:
          continue
        seen = True
        s = e.selfdriveState
        sound = str(s.alertSound)
        key = s.alertType or (sound if sound != "none" else "")
        t = e.logMonoTime/1e9
        if not key:
          active = None
          continue
        if active is None or active["type"] != key or not 0 <= t-active["end"] <= 1:
          active = dict(type=key, start=t, text=" / ".join(filter(None,[s.alertText1,s.alertText2]))[:200],
                        segments=[], sounds=set(), first=num, route=route)
          rows.append(active)
        active["end"] = t
        if sound != "none":
          active["sounds"].add(sound)
        if not active["segments"] or active["segments"][-1] != folder.name:
          active["segments"].append(folder.name)
        active["last"] = num
      if not seen:
        issues.append(folder.name + " 未讀到有效警示狀態")
        active = None
    except InterruptedError:
      raise
    except Exception as exc:
      issues.append(folder.name + " 讀取不完整 " + type(exc).__name__)
      active = None
    for row in rows[start:]:
      row["clock"] = datetime.fromtimestamp(row["start"]+offset,TZ).strftime("%Y-%m-%d %H:%M:%S") if offset else "時間未知"
  return rows, files, issues


def render(result, full=False):
  rows, files, issues = result
  lines = ["EV6 警示分段｜台灣時間｜" + ("rlog 完整掃描" if full else "qlog 快掃，可能漏掉短警示"),
           f"檢查 {len(files)} 段，觀測到 {len(rows)} 次提示或警示。段號依資料夾原編號，從 0 起。",
           "音效表示系統要求播放，不保證喇叭實際發聲。缺檔與讀取問題列於末尾。", ""]
  lines.append("【要上傳的分段｜有音效，已去重】")
  by_segment = {}
  for row in rows:
    if row["sounds"]:
      for name in row["segments"]:
        by_segment.setdefault(name, []).append(row)
  if not by_segment:
    lines.append("這次掃描未找到帶音效的紀錄。")
  for name, group in reversed(list(by_segment.items())):
    raw = files[name]
    lines.append(f"備註：{name}  ｜ {raw.name if raw else 'rlog 已缺失'}")
    lines.append("  " + group[0]["clock"] + " 起  " + "、".join(f"{k} × {v}" for k,v in Counter(r["type"] for r in group).items()))
  lines.append("")
  for title, audible in [("有音效", True), ("其他畫面提示", False)]:
    group = [r for r in rows if bool(r["sounds"]) == audible]
    lines.append(f"【{title}】{len(group)} 次")
    for r in sorted(group, key=lambda x: (x["route"],x["start"]), reverse=True):
      span = str(r["first"]) if r["first"] == r["last"] else f'{r["first"]}–{r["last"]}'
      lines.append(f'第 {span} 段 ｜ {r["clock"]} ｜ {r["type"]} ｜ {", ".join(sorted(r["sounds"]))}')
      lines.append("  " + r["text"].replace("\n"," "))
      for name in r["segments"]:
        lines.append("  "+name+"/"+(files[name].name if files[name] else "rlog 已缺失"))
    lines.append("")
  lines.append("【事件次數】")
  lines.extend(f"{key} × {count}" for key,count in Counter(r["type"] for r in rows).most_common())
  lines.extend(["",f"【掃描問題】{len(issues)}", *issues])
  return "\n".join(lines)+"\n"


def export(result):
  rows, files, issues = result
  events = [{"clock": row["clock"], "route": row["route"], "type": row["type"], "text": row["text"],
             "sounds": sorted(row["sounds"]),
             "files": [{"folder": name, "rlog": files[name].name if files[name] else None} for name in row["segments"]]}
            for row in rows]
  return {"summary": render(result), "events": events, "issues": issues, "scanned": len(files)}


def device_report(as_json=False):
  import json
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  params = Params()
  def allowed():
    return params.get_bool("IsOffroad")
  if not allowed():
    return 403, "請先熄火並保持裝置連線。"
  if not LOCK.acquire(False):
    return 429, "掃描中，請稍候。"
  try:
    result = scan(Paths.log_root(), allowed=allowed)
    return 200, json.dumps(export(result), ensure_ascii=False) if as_json else render(result)
  except InterruptedError:
    return 403, "已停止掃描，請熄火後重試。"
  except OSError:
    return 503, "記錄目錄無法讀取。"
  finally:
    LOCK.release()


def main():
  p = argparse.ArgumentParser()
  p.add_argument("--root", type=Path, help="離線 logs 目錄")
  p.add_argument("--segments", type=int, default=120)
  p.add_argument("--full", action="store_true", help="直接讀取 rlog")
  p.add_argument("--pack", type=Path, help="另存本機 ZIP，不會上傳")
  p.add_argument("--audible-zip", type=Path, help="自動打包這次掃描有警示音的所有可用分段及清單")
  p.add_argument("--route", help="只打包指定行程")
  p.add_argument("--numbers", type=int, nargs="+", help="只打包指定段號")
  args = p.parse_args()
  if args.audible_zip and (args.pack or args.route or args.numbers):
    p.error("自動打包不能同時指定手動選段")
  if args.segments < 1 or (args.pack and (not args.route or not args.numbers)):
    p.error("打包須指定 --route 及 --numbers，掃描段數須為正數")
  allowed = lambda: True
  if args.root is None:
    from openpilot.common.hardware.hw import Paths
    from openpilot.common.params import Params
    args.root = Path(Paths.log_root())
    params = Params()
    allowed = lambda: params.get_bool("IsOffroad")
  if not allowed():
    p.error("請先熄火")
  result = scan(args.root,args.segments,args.full,allowed)
  print(render(result,args.full))
  if args.audible_zip:
    selected = {name for row in result[0] if row["sounds"] for name in row["segments"] if result[1][name]}
    if not selected:
      p.error("找不到有音效且仍有 rlog 的分段")
  elif args.pack:
    selected = {f"{args.route}--{n}" for n in args.numbers}
    if not all(result[1].get(k) for k in selected):
      p.error("指定段號不在本次掃描內或 rlog 缺失")
  if args.pack or args.audible_zip:
    with ZipFile(args.pack or args.audible_zip, "x") as archive:
      if args.audible_zip:
        archive.writestr("segments.txt", render(result, args.full))
      for name in sorted(selected):
        if not allowed():
          raise InterruptedError()
        f = result[1][name]
        archive.write(f,name+"/"+f.name)


if __name__ == "__main__":
  main()
