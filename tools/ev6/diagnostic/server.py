"""Independent off-road viewer. No CAN sockets or writes to Params."""
import html
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, quote, urlsplit

from nav_check import drives

ROOT = Path(__file__).resolve().parent
TEMPLATE = (ROOT / "report.html").read_text()
HEAD = """<!doctype html><html lang=zh-Hant><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>EV6 診斷 V2</title><style>
body{margin:18px auto;padding:0 14px;max-width:850px;background:#0a151b;color:#eff;font:16px/1.5 sans-serif}
h1{font-size:21px}a{display:block;color:#76e6cf;background:#162e37;margin:8px 0;padding:12px;border-radius:10px}
a.can{margin:-4px 0 14px 22px;padding:9px 12px;font-size:14px;background:#10222a}pre{white-space:pre-wrap;overflow-wrap:anywhere}summary{cursor:pointer}small{color:#b1c6cc}
</style><h1>EV6 · 離線行程診斷</h1>"""

EXPORTS = "/data/media/0"  # /tmp of the C4 is memory
EXPORT_TYPES = {"CAN.html": "text/html; charset=utf-8", "CAN.zip": "application/zip"}
CAN_READY = """<h2>全部的 CAN 資料</h2><a href="/can/CAN.html">打開查詢頁（可以搜尋）</a><a href="/can/CAN.zip" download>下載全部（查詢頁和 4 張表格，ZIP）</a>
<small>發動車子或選另一趟之後就會清掉，要留的請先下載。</small>"""


class Viewer:
  def __init__(self, params):
    self.params = params
    self.process = self.file = None
    self.body = ""
    self.name = ""
    self.can = ""         # the drive whose CAN export is being made or ready
    self.folder = None    # where the export is

  def offroad(self):
    return self.params.get_bool("IsOffroad")

  def stop(self):
    if self.process is not None:
      if self.process.poll() is None:
        self.process.kill()
      self.process.wait()
      self.process = None
    if self.file:
      self.file.close()
      self.file = None

  def forget(self):
    self.stop()
    self.body = self.name = self.can = ""
    if self.folder:
      self.folder.cleanup()
      self.folder = None

  def tick(self):
    if not self.offroad():
      self.forget()
    elif self.process is not None and self.process.poll() is not None:
      try:
        self.file.seek(0)
        lines = self.file.read().decode(errors="replace").splitlines()
        if self.can:
          if self.process.returncode or not lines or lines[-1] != "CAN_READY":
            self.body = "<p>CAN 整理失敗。</p>"
          else:
            self.body = CAN_READY
        elif self.process.returncode or not lines or not lines[-1].startswith("EV6_REPORT "):
          self.body = "<p>分析失敗，請檢查 rlog 和 LogReader 相容性。</p>"
        else:
          data = json.loads(lines.pop()[11:])
          safe = json.dumps(data, ensure_ascii=False).replace("<", r"\u003c")
          self.body = TEMPLATE.replace("__REPORT__", safe)
        self.body += "<details><summary>分析明細</summary><pre>" + html.escape("\n".join(lines)) + "</pre></details>"
      finally:
        self.stop()

  def progress(self):
    # pread leaves the place alone where the analysis goes on writing
    lines = os.pread(self.file.fileno(), 100_000, 0).decode(errors="replace").splitlines()
    done = [line for line in lines if line.startswith("讀完")]
    return html.escape(done[-1] + " 段") if done else "開始讀取，較長的行程要等幾分鐘"

  def export(self, name):
    """A finished CAN export: (type, content)"""
    self.tick()
    if name not in EXPORT_TYPES or not self.can or self.process is not None or self.folder is None:
      return None
    path = Path(self.folder.name) / name
    return (EXPORT_TYPES[name], path.read_bytes()) if path.is_file() else None

  def page(self, name, can=""):
    self.tick()
    if not self.offroad():
      return HEAD + '<p>請停妥車輛並切換至 Offroad。</p><a href="/hda">重新整理</a>'
    found = drives()
    if can and can in found and self.process is None:
      self.forget()
      self.name = self.can = can
      self.folder, self.file = tempfile.TemporaryDirectory(dir=EXPORTS if os.path.isdir(EXPORTS) else None), tempfile.TemporaryFile()
      self.process = subprocess.Popen([sys.executable, str(ROOT / "can_export.py"), "--drive", can, "--out", self.folder.name],
                                      stdout=self.file, stderr=subprocess.STDOUT)
    elif name and name in found and self.process is None:
      self.forget()
      self.name, self.body = name, ""
      self.file = tempfile.TemporaryFile()
      self.process = subprocess.Popen([sys.executable, str(ROOT / "nav_check.py"), "--drive", name],
                                      stdout=self.file, stderr=subprocess.STDOUT)
    if self.process:
      return HEAD + '<meta http-equiv="refresh" content="3;url=/hda"><p>分析中… ' + html.escape(self.name) + '</p><p>' + self.progress() + '</p>'
    page = HEAD + html.escape(self.name) + self.body + "<h2>選擇行程</h2>"
    if not found:
      page += "找不到歷史 rlog。"
    for route, paths in found.items():
      date = time.strftime("%Y/%m/%d %H:%M", time.gmtime(os.path.getmtime(paths[-1]) + 28800))
      page += f'<a href="/hda?drive={quote(route, safe="")}">{date} · {len(paths)} 段</a>'
      page += f'<a class=can href="/hda?can={quote(route, safe="")}">↳ 整理這趟全部的 CAN 資料</a>'
    return page


def local_host(header):
  """Only an IP or a local name, like system/mapweb: other web sites cannot read the page through DNS."""
  host = (header or "").rsplit(":", 1)[0].strip("[]").lower()
  if host == "localhost" or host.endswith(".local"):
    return True
  try:
    ipaddress.ip_address(host)
    return True
  except ValueError:
    return False


class Handler(BaseHTTPRequestHandler):
  timeout = 2

  def log_message(self, *args):
    pass

  def do_GET(self):
    if not local_host(self.headers.get("Host")):
      self.send_error(403)
      return
    url = urlsplit(self.path)
    if url.path.startswith("/can/"):
      found = self.server.viewer.export(url.path[5:])
      if found is None:
        self.send_error(404)
        return
      self.answer(*found)
      return
    if url.path not in ("/", "/hda"):
      self.send_error(404)
      return
    query = parse_qs(url.query)
    self.answer("text/html; charset=utf-8", self.server.viewer.page(query.get("drive", [""])[0], query.get("can", [""])[0]).encode())

  def answer(self, kind, body):
    self.send_response(200)
    self.send_header("Content-Type", kind)
    self.send_header("Cache-Control", "no-store")
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)


def serve(viewer, port=8100):
  with HTTPServer(("", port), Handler) as server:
    server.viewer = viewer
    server.timeout = 0.5
    print(f"EV6 診斷 http://<C4 IP>:{port}/hda", flush=True)
    while True:
      try:
        viewer.tick()
      except Exception as e:  # one drive that cannot be shown does not end the page
        viewer.body = "<p>分析失敗：" + html.escape(repr(e)) + "</p>"
      server.handle_request()


def main():
  from openpilot.common.params import Params
  os.nice(10)
  viewer = Viewer(Params())
  try:
    while True:  # the manager does not start it again by itself
      try:
        serve(viewer)
      except OSError as e:
        print("EV6 診斷：埠 8100 無法使用，可能已經在執行，10 秒後再試", e, flush=True)
        time.sleep(10)
  except KeyboardInterrupt:
    pass
  finally:
    viewer.stop()


if __name__ == "__main__":
  main()
