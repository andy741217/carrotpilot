#!/usr/bin/env python3
"""Does the map of HERE know the lanes of our roads? Asks for the API key once, fetches the roads around us, says what is in them and packs all
of it, together with the offline map and what the car has seen of the lanes, into one file for the phone.

On the C4:  python3 /data/openpilot/tools/ev6/here_check.py            around the last place of the car
            python3 /data/openpilot/tools/ev6/here_check.py 23.03 120.19   around another one
            python3 /data/openpilot/tools/ev6/here_check.py --new-key      with another key
            python3 /data/openpilot/tools/ev6/here_check.py --no-here      without HERE and a key: only what the car has seen
"""
import collections
import getpass
import gzip
import http.server
import importlib.util
import json
import math
import os
import re
import socket
import sys
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
KEY_FILE = Path("/data/ev6_here_key")
OUT_FILE = Path("/data/ev6_here_check.json.gz")
LANE_FOLDER = Path("/data/ev6_lanes")
SERVICE = "https://smap.hereapi.com/v8/maps/attributes"
LAYERS = ("ROAD_GEOM", "LANE", "LINK_ATTRIBUTE", "ROAD_NAME")
RADIUS = 2500.0  # m
MOST_CALLS = 120
PORT, MINUTES = 8101, 15


def key(new=False) -> str:
  if not new and KEY_FILE.is_file():
    return KEY_FILE.read_text().strip()
  value = getpass.getpass("貼上 HERE 的 API Key 後按 Enter（畫面不會顯示）：").strip()
  if not re.fullmatch(r"[A-Za-z0-9_\-]{20,100}", value):
    sys.exit("這不像 API Key，沒有存。請再執行一次。")
  handle = os.open(KEY_FILE, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(handle, "w") as f:
    f.write(value)
  os.chmod(KEY_FILE, 0o600)
  print("已存進 C4。")
  return value


def place(words) -> tuple[float, float]:
  if len(words) == 2:
    return float(words[0]), float(words[1])
  try:
    from openpilot.common.params import Params
    fix = json.loads(Params().get("LastGPSPositionFused") or "{}")
    return float(fix["latitude"]), float(fix["longitude"])
  except Exception:
    pass
  for path in sorted(LANE_FOLDER.glob("*.csv"), reverse=True):
    try:
      row = path.read_text().splitlines()[-1].split(",")
      return float(row[1]), float(row[2])
    except (IndexError, ValueError):
      continue
  sys.exit("不知道車在哪裡。請在後面加上緯度和經度，例如： here_check.py 23.03 120.19")


def tiles(lat, lon, kind) -> list[int]:
  """HERE: a tile is 180 degrees / 2^level wide, the level is the class of the road + 8"""
  level = kind + 8
  size = 180 / 2 ** level
  north = math.degrees(RADIUS / 6378137.0)
  east = north / math.cos(math.radians(lat))
  rows = range(int((lat - north + 90) / size), int((lat + north + 90) / size) + 1)
  columns = range(int((lon - east + 180) / size), int((lon + east + 180) / size) + 1)
  return [y * 2 * 2 ** level + x for y in rows for x in columns]


def fetch(layer, tile, secret) -> list[dict]:
  url = SERVICE + "?" + urllib.parse.urlencode({"layers": layer, "in": f"tile:{tile}", "apiKey": secret})
  try:
    with urllib.request.urlopen(url, timeout=30) as answer:
      data = json.load(answer)
  except urllib.error.HTTPError as e:
    text = e.read(600).decode(errors="replace").replace(secret, "***")
    if e.code in (401, 403):
      sys.exit("\n".join((f"HERE 不接受（{e.code}）：{text}", "金鑰打錯就用 --new-key 再貼一次；剛建立的金鑰可能要等幾分鐘。",
                          "如果說沒有權限，代表免費帳號沒開這個服務，把這行截圖給我。")))
    if e.code == 429:
      sys.exit("HERE 說太多次了，明天再試。")
    raise RuntimeError(f"{e.code} {text[:200]}") from None
  except urllib.error.URLError as e:
    sys.exit(f"連不到 HERE，請確認 C4 有網路：{e.reason}")
  return [row for tile_ in data.get("Tiles", []) for row in tile_.get("Rows", [])]


def summary(rows) -> list[str]:
  """Each column: in how much of the rows it has a value, and the most frequent ones"""
  names = dict.fromkeys(name for row in rows for name in row)
  out = []
  for name in names:
    values = collections.Counter(str(row[name])[:24] for row in rows if row.get(name) not in (None, "", "null"))
    top = "  ".join(f"{value}×{n}" for value, n in values.most_common(4))
    out.append(f"  {name}: {round(100 * sum(values.values()) / len(rows))}%  {top}")
  return out


def ours(lat, lon) -> list:
  """The same roads in the offline map that we draw now"""
  try:
    from openpilot.common.hardware.hw import Paths
    spec = importlib.util.spec_from_file_location("map_tiles", ROOT / "openpilot/selfdrive/ui/mici/onroad/map_tiles.py")  # its package needs the screen
    map_tiles = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(map_tiles)
    north = math.degrees(RADIUS / 6378137.0)
    tile = map_tiles.Tile(map_tiles.unpack_file(map_tiles.tile_path(Path(Paths.mapd_root()) / "offline", lat, lon)))
    return [[nodes.round(7).tolist(), int(lanes), int(kind), one_way] for nodes, lanes, kind, one_way in
            tile.near(lat, lon, north, north / math.cos(math.radians(lat)))]
  except Exception as e:
    print(f"（讀不到離線地圖，略過：{e!r}）")
    return []


def share(path):
  """The file for the phone, once and only this one"""
  class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
      if self.path != "/" + path.name:
        self.send_error(404)
        return
      data = path.read_bytes()
      self.send_response(200)
      self.send_header("Content-Type", "application/octet-stream")
      self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
      self.send_header("Content-Length", str(len(data)))
      self.end_headers()
      self.wfile.write(data)
      self.server.done = True

    def log_message(self, *args):
      pass

  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    try:
      s.connect(("10.255.255.255", 1))
      address = s.getsockname()[0]
    except OSError:
      address = "<C4 的 IP>"
  with http.server.HTTPServer(("0.0.0.0", PORT), Handler) as server:
    server.done, server.timeout = False, 5
    print(f"\n用手機瀏覽器開這個網址就會下載（{MINUTES} 分鐘內）：\n\n  http://{address}:{PORT}/{path.name}\n")
    for _ in range(MINUTES * 12):
      server.handle_request()
      if server.done:
        print("手機已下載。把檔案傳給我就可以了。")
        return
  print("時間到，再執行一次就會重新開放。")


def main():
  words = [w for w in sys.argv[1:] if not w.startswith("--")]
  here = "--no-here" not in sys.argv
  secret = key("--new-key" in sys.argv) if here else ""
  lat, lon = place(words)
  wanted = [(f"{layer}_FC{kind}", tile) for kind in range(1, 6) for layer in LAYERS for tile in tiles(lat, lon, kind)] if here else []
  if len(wanted) > MOST_CALLS:
    sys.exit(f"要抓 {len(wanted)} 次，太多了。")
  if here:
    print(f"車在 {lat:.4f}, {lon:.4f}。跟 HERE 要 {len(wanted)} 塊資料…")
  found, failed = collections.defaultdict(list), []
  for i, (layer, tile) in enumerate(wanted, 1):
    try:
      found[layer] += fetch(layer, tile, secret)
    except (RuntimeError, ValueError, OSError) as e:
      failed.append(f"{layer} {tile}: {e}")
    print(f"\r  {i}/{len(wanted)}", end="", flush=True)
  for layer in LAYERS if here else ():
    rows = [row for kind in range(1, 6) for row in found[f"{layer}_FC{kind}"]]
    print(f"\n{layer}：{len(rows)} 筆")
    if rows and layer in ("LANE", "LINK_ATTRIBUTE"):
      print("\n".join(summary(rows)))
  for line in failed[:5]:
    print("失敗：" + line)
  seen = {path.name: path.read_text() for path in sorted(LANE_FOLDER.glob("*.csv"))[-5:]} if LANE_FOLDER.is_dir() else {}
  lines = sum(max(len(text.splitlines()) - 1, 0) for text in seen.values())
  print(f"\n車子記了 {lines} 筆車道，大約 {lines * 5 / 1000:.1f} 公里。")
  if not here and not lines:
    sys.exit("還沒有記錄。開著手機頁開一趟再來。")
  with gzip.open(OUT_FILE, "wt", encoding="utf-8") as f:
    json.dump({"place": [lat, lon], "here": found, "failed": failed, "ours": ours(lat, lon), "seen": seen}, f, ensure_ascii=False)
  print(f"\n檔案 {OUT_FILE.stat().st_size / 1024:.0f} KB。裡面有地圖、你開過的位置和看到的車道線，沒有金鑰。")
  share(OUT_FILE)


if __name__ == "__main__":
  sys.path.insert(0, str(ROOT))
  main()
