"""Independent off-road viewer. No CAN sockets or writes to Params."""
import html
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
pre{white-space:pre-wrap;overflow-wrap:anywhere}summary{cursor:pointer}small{color:#b1c6cc}
</style><h1>EV6 · 離線行程診斷</h1>"""


class Viewer:
  def __init__(self, params):
    self.params = params
    self.process = self.file = None
    self.body = ""
    self.name = ""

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

  def tick(self):
    if not self.offroad():
      self.stop()
      self.body = self.name = ""
    elif self.process is not None and self.process.poll() is not None:
      try:
        self.file.seek(0)
        lines = self.file.read().decode(errors="replace").splitlines()
        if self.process.returncode or not lines or not lines[-1].startswith("EV6_REPORT "):
          self.body = "<p>分析失敗，請檢查 rlog 和 LogReader 相容性。</p>"
        else:
          data = json.loads(lines.pop()[11:])
          safe = json.dumps(data, ensure_ascii=False).replace("<", r"\u003c")
          self.body = TEMPLATE.replace("__REPORT__", safe)
        self.body += "<details><summary>分析明細</summary><pre>" + html.escape("\n".join(lines)) + "</pre></details>"
      finally:
        self.stop()

  def page(self, name):
    self.tick()
    if not self.offroad():
      return HEAD + '<p>請停妥車輛並切換至 Offroad。</p><a href="/hda">重新整理</a>'
    found = drives()
    if name and name in found and self.process is None:
      self.name, self.body = name, ""
      self.file = tempfile.TemporaryFile()
      self.process = subprocess.Popen([sys.executable, str(ROOT / "nav_check.py"), "--drive", name],
                                      stdout=self.file, stderr=subprocess.STDOUT)
    if self.process:
      return HEAD + '<meta http-equiv="refresh" content="3;url=/hda"><p>分析中… ' + html.escape(self.name) + '</p>'
    page = HEAD + html.escape(self.name) + self.body + "<h2>選擇行程</h2>"
    if not found:
      page += "找不到歷史 rlog。"
    for route, paths in found.items():
      date = time.strftime("%Y/%m/%d %H:%M", time.gmtime(os.path.getmtime(paths[-1]) + 28800))
      page += f'<a href="/hda?drive={quote(route, safe="")}">{date} · {len(paths)} 段</a>'
    return page


class Handler(BaseHTTPRequestHandler):
  timeout = 2

  def do_GET(self):
    url = urlsplit(self.path)
    if url.path not in ("/", "/hda"):
      self.send_error(404)
      return
    body = self.server.viewer.page(parse_qs(url.query).get("drive", [""])[0]).encode()
    self.send_response(200)
    self.send_header("Content-Type", "text/html; charset=utf-8")
    self.send_header("Cache-Control", "no-store")
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)


if __name__ == "__main__":
  from openpilot.common.params import Params
  viewer = Viewer(Params())
  with HTTPServer(("", 8100), Handler) as server:
    server.viewer = viewer
    server.timeout = 0.5
    print("EV6 診斷 http://<C4 IP>:8100/hda · Ctrl+C 結束")
    try:
      while True:
        viewer.tick()
        server.handle_request()
    except KeyboardInterrupt:
      pass
    finally:
      viewer.stop()
