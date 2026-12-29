#!/usr/bin/env python3
"""Fetches the offline routing: Valhalla and the map of Taiwan that the branch valhalla-tw of this repository makes on GitHub.

With the car off:  cd /data/openpilot && PYTHONPATH=. python3 openpilot/selfdrive/navigation/offline_map.py
It switches the offline routes on when a test route works. "remove" as argument deletes everything again.
"""
import hashlib
import json
import os
import shutil
import sys
import zipfile

import requests

from openpilot.selfdrive.navigation import offline_route

RELEASES = "https://api.github.com/repos/andy741217/carrotpilot/releases?per_page=100"
ENGINE_SHA256 = "ae53672819129a7dbe18c097d5413cb35b289503d9d289816431955c652b1cd8"  # pyvalhalla 3.9.3 for the C4, from PyPI: this is the part that runs
MOST = 3_000_000_000  # bytes
TEST = (120.2126, 22.9971), (120.1606, 23.0015)  # across Tainan


def latest() -> dict[str, str]:
  """name -> address of the files of the newest map"""
  answer = requests.get(RELEASES, timeout=20)
  answer.raise_for_status()
  maps = [r for r in answer.json() if r["tag_name"].startswith("valhalla-tw-") and any(a["name"] == offline_route.MANIFEST for a in r["assets"])]
  if not maps:
    raise RuntimeError("GitHub 上還沒有地圖")
  newest = max(maps, key=lambda r: int(r["tag_name"].rsplit("-", 1)[1]))
  return {a["name"]: a["browser_download_url"] for a in newest["assets"]}


def fetch(url, about, path):
  """Only a file with the right checksum gets its name"""
  if not 0 < about["size"] < MOST:
    raise RuntimeError("size")
  digest, have = hashlib.sha256(), 0
  with requests.get(url, stream=True, timeout=30) as answer, open(path, "wb") as f:
    answer.raise_for_status()
    for part in answer.iter_content(1 << 20):
      have += len(part)
      if have > about["size"]:
        break
      digest.update(part)
      f.write(part)
      print(f"\r{path.name} {100 * have // about['size']}%", end="", flush=True)
  print()
  if have != about["size"] or digest.hexdigest() != about["sha256"]:
    path.unlink()
    raise RuntimeError(f"{path.name} 下載不完整，請再試一次")


def unpack(root, engine, tiles, unpacked):
  import zstandard
  new = root / "engine.new"
  shutil.rmtree(new, ignore_errors=True)
  with zipfile.ZipFile(engine) as z:
    z.extractall(new, [n for n in z.namelist() if "/bin/" not in n])  # the tools that make maps are not needed
  with open(tiles, "rb") as src, open(root / "tiles.new", "wb") as dst:
    zstandard.ZstdDecompressor().copy_stream(src, dst)
    dst.flush()
    os.fsync(dst.fileno())
  if (root / "tiles.new").stat().st_size != unpacked:
    raise RuntimeError("地圖解壓縮後大小不對")
  (root / offline_route.MANIFEST).unlink(missing_ok=True)
  shutil.rmtree(root / offline_route.ENGINE, ignore_errors=True)
  os.replace(new, root / offline_route.ENGINE)
  os.replace(root / "tiles.new", root / offline_route.TILES)


def install(root=None):
  root = root or offline_route.ROOT
  files = latest()
  answer = requests.get(files[offline_route.MANIFEST], timeout=20)
  answer.raise_for_status()
  manifest = answer.json()
  tiles, engine = manifest["tiles"], manifest["engine"]
  if engine["sha256"] != ENGINE_SHA256:
    raise RuntimeError("Valhalla 的版本不對，請先更新 C4")
  root.mkdir(parents=True, exist_ok=True)
  need = tiles["size"] + tiles["unpacked"] + 5 * engine["size"] + 1_000_000_000
  if shutil.disk_usage(root).free < need:
    raise RuntimeError(f"C4 空間不夠，要 {need / 1e9:.1f} GB")
  parts = root / "map.part", root / "engine.part"
  try:
    fetch(files[tiles["name"]], tiles, parts[0])
    fetch(files[engine["name"]], engine, parts[1])
    print("解壓縮中…")
    unpack(root, parts[1], parts[0], tiles["unpacked"])
  finally:
    for p in (*parts, root / "tiles.new"):
      p.unlink(missing_ok=True)
  (root / offline_route.MANIFEST).write_text(json.dumps(manifest))
  return manifest


def main():
  from openpilot.common.params import Params
  params = Params()
  if not params.get_bool("IsOffroad"):
    sys.exit("請先熄火再執行")
  if sys.argv[1:] == ["remove"]:
    params.put_bool(offline_route.PARAM, False, block=True)
    shutil.rmtree(offline_route.ROOT, ignore_errors=True)
    print("已移除")
    return
  try:
    manifest = install()
    route = offline_route.OfflineRouter().routes(*TEST)[0]
  except (RuntimeError, OSError, requests.exceptions.RequestException, KeyError, ValueError) as e:
    sys.exit(f"失敗：{e}")
  params.put_bool(offline_route.PARAM, True, block=True)
  print(f"完成，地圖 {manifest['made']}，試算 {route['distance'] / 1000:.1f} 公里。離線路線已開啟，不用重開")


if __name__ == "__main__":
  main()
