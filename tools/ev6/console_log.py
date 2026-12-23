#!/usr/bin/env python3
"""Keeps what openpilot prints in tmux. Fed by `tmux pipe-pane` from launch_chffrplus.sh.

Files: /data/ev6_console/console.log and four older ones, 5 MB each at most.
"""
import os
import re
import sys
import time
from pathlib import Path

FOLDER = Path("/data/ev6_console")
MAX_BYTES, OLD_FILES = 5_000_000, 4
MAX_LINE = 2000
COLORS = re.compile(rb"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07|[\x00-\x08\x0b-\x1f\x7f]")


def rotate(folder, old_files=OLD_FILES):
  for i in range(old_files, 0, -1):
    source = folder / ("console.log" if i == 1 else f"console.{i - 1}.log")
    if source.exists():
      source.replace(folder / f"console.{i}.log")


def record(stream, folder, max_bytes=MAX_BYTES):
  folder.mkdir(parents=True, exist_ok=True)
  path = folder / "console.log"
  out = open(path, "ab")
  out.write(f"\n===== boot {time.strftime('%Y-%m-%d %H:%M:%S')} =====\n".encode())
  while line := stream.readline(MAX_LINE):
    text = COLORS.sub(b"", line.split(b"\r")[-1] if line.endswith(b"\n") and not line.endswith(b"\r\n") else line).strip()
    if text:
      out.write(time.strftime("%H:%M:%S ").encode() + text + b"\n")
      out.flush()
    if out.tell() > max_bytes:
      out.close()
      rotate(folder)
      out = open(path, "ab")
  out.close()


if __name__ == "__main__":
  try:
    os.nice(19)
    record(sys.stdin.buffer, FOLDER)
  except (OSError, KeyboardInterrupt):  # a full disk must not matter to anything else
    pass
