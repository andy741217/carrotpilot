"""EV6 offline review. No messaging or control outputs."""
import json
from collections import Counter
from datetime import datetime, timedelta, timezone
from pathlib import Path

GROUP = {"brake": "Radar", "lost": "Radar", "nobody": "Radar", "shows": "Radar", "next brakes": "Radar",
         "scooter": "Scooter", "runs into": "Rear", "queue": "Queue", "signal": "Pass", "slow": "Pass",
         "cut in": "CutIn", "merges": "CutIn", "across": "Cross", "tight": "Lane", "lane": "Lane"}
LABEL = {"Radar": "雷達與急減速", "Scooter": "機車通過", "Rear": "後方來車", "Queue": "鄰車回堵",
         "Pass": "超車情境", "CutIn": "切入與匯入", "Cross": "橫向來車", "Lane": "側距與車道偏移"}


class Options:
  def __init__(self, params=None):
    def on(key):
      return params is None or bool(params.get("Ev6Shadow" + key, return_default=True))

    self.groups = {key for key in LABEL if on(key)}
    self.clips = on("Clips")
    self.daily = params is not None and on("Daily")
    limit = params.get("Ev6ShadowLimit", return_default=True) if params is not None else 2048
    self.limit = (limit if limit in (256, 512, 1024, 2048) else 2048) * 1024**2


def read_days(folder):
  try:
    data = json.loads((Path(folder) / "shadow-days.json").read_text())
    return {day: row for day, row in data.items() if isinstance(row, dict)}
  except (OSError, ValueError, AttributeError):
    return {}


def report(folder):
  lines = ["EV6 影子模式｜每日觸發次數（台灣時間）", "同一片段可含多個事件。次數不代表正確率。", ""]
  for day, row in sorted(read_days(folder).items(), reverse=True):
    lines.append(day)
    lines.extend(f"  {label}  {row.get(key, 0)}" for key, label in LABEL.items())
    lines.append("")
  if len(lines) == 3:
    lines.append("尚無紀錄。請確認 sunnylink 影子模式與每日報告已啟用。")
  return "\n".join(lines).encode()


class Daily:
  def __init__(self, folder):
    self.folder = folder
    self.days = read_days(folder)
    self.current = None

  def count(self, stamp, triggers):
    day = datetime.fromtimestamp(stamp, timezone(timedelta(hours=8))).date().isoformat()
    if self.current == day and not triggers:
      return
    counts = Counter(self.days.get(day, {}))
    counts.update(GROUP[name] for name in triggers)
    self.days[day] = dict(counts)
    self.days = {d: self.days[d] for d in sorted(self.days)[-30:]}
    self.folder.mkdir(parents=True, exist_ok=True)
    temp = self.folder / "shadow-days.tmp"
    temp.write_text(json.dumps(self.days))
    temp.replace(self.folder / "shadow-days.json")
    self.current = day


def trim(folder, newest_first, limit):
  # Only touch completed replay files selected by the recorder's filename pattern.
  total = 0
  for name in newest_first:
    path = folder / name
    try:
      total += path.stat().st_size
      if total > limit:
        path.unlink()
    except FileNotFoundError:
      continue
