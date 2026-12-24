#!/usr/bin/env python3
"""Loads the Parallax driving model (767 MB, for the Chestnut) from comma's public model storage while the car is off.

It is too large for this repository. It is kept in /data/media/0/parallax, so it stays there over updates, and nothing uses it before its
SHA-256 is right. By hand, with the car off:  cd /data/openpilot && PYTHONPATH=. python3 openpilot/selfdrive/modeld/parallax/download.py
"""
import hashlib
import os
import shutil
import time
import urllib.request
from pathlib import Path

SHA256 = "878e30aee913f0a35290feb86d0073cb3fd31aee6df7f92b7d68837baeec82cb"  # commaai/openpilot 2d80893e, big_driving_parallax_tinygrad.pkl
SIZE = 766865004
URL = f"https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/{SHA256}"  # the address that commaai/openpilot's lfs.py uses
FOLDER = Path(os.environ.get("PARALLAX_MODEL_DIR", "/data/media/0/parallax"))
MODEL = FOLDER / "big_driving_parallax_tinygrad.pkl"
SPARE = 2 * 1024 ** 3  # bytes that stay free for the drives
CHUNK = 1024 * 1024
RETRY = 60.0  # s


def ready() -> bool:
  """The file gets this name only after its SHA-256 was checked."""
  try:
    return MODEL.stat().st_size == SIZE
  except OSError:
    return False


def sha256(path) -> str:
  with open(path, "rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def download(show=lambda text: None, allowed=lambda: True) -> bool:
  """Goes on where the last try stopped. False when it was told to stop, raises OSError when it did not work."""
  if ready():
    return True
  FOLDER.mkdir(parents=True, exist_ok=True)
  part = MODEL.with_suffix(".part")
  have = part.stat().st_size if part.exists() else 0
  if have > SIZE:
    part.unlink()
    have = 0
  if shutil.disk_usage(FOLDER).free < SIZE - have + SPARE:
    raise OSError("空間不足")
  if have < SIZE:
    request = urllib.request.Request(URL, headers={"Range": f"bytes={have}-", "User-Agent": "openpilot-lfs"})
    with urllib.request.urlopen(request, timeout=30) as response:
      if response.status != 206:  # the server sends the whole file
        have = 0
      with open(part, "ab" if have else "wb") as f:
        shown = 0.0
        while data := response.read(CHUNK):
          if not allowed():
            return False
          f.write(data)
          have += len(data)
          if have > SIZE:
            raise OSError("檔案大小不對")
          if time.monotonic() - shown > 1.0:
            shown = time.monotonic()
            show(f"下載中 {100 * have // SIZE}%")
        f.flush()
        os.fsync(f.fileno())
    if have < SIZE:
      raise OSError("連線中斷")
  show("核對中")
  if sha256(part) != SHA256:
    part.unlink()
    raise OSError("核對失敗，重新下載")
  os.replace(part, MODEL)
  return True


def main():
  """The manager runs this while the car is off. Only over networks that are not metered."""
  from openpilot.cereal import log, messaging
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  os.nice(15)
  params = Params()
  sm = messaging.SubMaster(["deviceState"])

  def allowed():
    sm.update(0)
    device = sm["deviceState"]
    return sm.seen["deviceState"] and not device.networkMetered and device.networkType != log.DeviceState.NetworkType.none

  def show(text):
    params.put("ParallaxDownload", text)

  while not ready():
    try:
      if allowed():
        download(show, allowed)
      else:
        show("等待 Wi-Fi")
    except (OSError, ValueError) as e:
      reason = str(e) if type(e) is OSError else type(e).__name__
      cloudlog.warning(f"parallax: download failed: {reason}")
      show(f"下載失敗：{reason[:60]}")
    if not ready():
      time.sleep(5.0 if not allowed() else RETRY)
  show("模型就緒")
  while True:
    time.sleep(3600)


if __name__ == "__main__":
  download(lambda text: print(f"\r{text}    ", end="", flush=True))
  print("\n模型就緒，下次發動使用")
