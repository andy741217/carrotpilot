"""Offroad Gmail worker. Credentials and the fixed recipient never enter Params."""
import base64
import html
import json
import os
import re
import time
from email.message import EmailMessage
from email.utils import make_msgid
from pathlib import Path
from urllib import parse, request, error

from openpilot.system.mapweb.alert_segments import scan, export
from openpilot.system.mapweb.shadow_log import report, read_days

HOME = Path("/data/ev6_mail")
SCOPE = "https://www.googleapis.com/auth/gmail.send"
TOKEN = "https://oauth2.googleapis.com/token"
SEND = "https://gmail.googleapis.com/gmail/v1/users/me/messages/send"
ROUTE = re.compile(r"[a-zA-Z0-9_.:-]{1,120}")
ADDRESS = re.compile(r"[a-zA-Z0-9._%+-]+@[a-zA-Z0-9.-]+\.[a-zA-Z]{2,63}")


def atomic(path, data):
  tmp = path.with_suffix(".tmp")
  with tmp.open("wb") as f:
    f.write(data)
    f.flush()
    os.fsync(f.fileno())
  tmp.replace(path)


def config(home):
  path = home / "account.json"
  if home.is_symlink() or path.is_symlink() or (home.stat().st_mode | path.stat().st_mode) & 0o077:
    raise PermissionError()
  data = json.loads(path.read_text())
  if not ADDRESS.fullmatch(data["to"]) or data["scopes"] != [SCOPE] or not all(data[k] for k in ("client_id","client_secret","refresh_token")):
    raise ValueError()
  return data


class NoRedirect(request.HTTPRedirectHandler):
  def redirect_request(self, *args, **kwargs):
    return None


def post(url, body, headers):
  opener = request.build_opener(request.ProxyHandler({}), NoRedirect())
  with opener.open(request.Request(url, body, headers), timeout=18) as r:
    return json.load(r)


def message(recipient, route, data):
  mail = EmailMessage()
  mail["To"] = recipient
  mail["Message-ID"] = make_msgid()
  mail["Subject"] = "EV6 影子報告｜" + route
  if data is None:
    mail.set_content("EV6 Gmail 授權測試。這封信沒有行程資料。")
  else:
    text = "行程 "+route+"\n"+data["summary"]+"\n"+data["daily"]
    mail.set_content(text)
    page = '<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><pre style="white-space:pre-wrap;overflow-wrap:anywhere">' + html.escape(text) + '</pre>'
    mail.add_attachment(page.encode(), maintype="text", subtype="html", filename="EV6-report.html")
    mail.add_attachment(json.dumps(data, ensure_ascii=False).encode(), maintype="application", subtype="json", filename="EV6-report.json")
  return json.dumps({"raw":base64.urlsafe_b64encode(mail.as_bytes()).decode()}).encode()


def deliver(job, account, allowed, transport=post):
  fields = {k: account[k] for k in ("client_id", "client_secret", "refresh_token")}
  if not allowed():
    return "已暫停"
  access = transport(TOKEN, parse.urlencode(dict(fields, grant_type="refresh_token")).encode(),
                     {"Content-Type":"application/x-www-form-urlencoded"})["access_token"]
  payload = job.read_bytes()
  if not allowed():
    return "已暫停"
  # A lost response is ambiguous. Never resend an unconfirmed submission automatically.
  pending = job.with_suffix(".uncertain")
  job.rename(pending)
  try:
    result = transport(SEND, payload, {"Authorization":"Bearer "+access, "Content-Type":"application/json"})
  except error.HTTPError as exc:
    if exc.code in (401, 403, 429):
      pending.rename(job)
      return "Google 暫拒，待重試"
    raise
  if not result.get("id"):
    return "寄送結果待確認"
  pending.unlink()
  return "已寄出"


def prepare(home, root, folder, route, account, allowed, only_sound, manual=False):
  if not ROUTE.fullmatch(route):
    return "行程編號無效"
  result = scan(root, limit=None, allowed=allowed, route_filter=route)
  data = export(result)
  if not data["scanned"]:
    return "找不到行程分段"
  if only_sound and not any(r["sounds"] for r in data["events"]):
    return "沒有偵測到音效，略過"
  data.update(route=route, daily=report(folder).decode(), days=read_days(folder))
  if not allowed():
    raise InterruptedError()
  job = home / (("manual-" if manual else "auto-")+route+".queue")
  if job.with_suffix(".uncertain").exists():
    return "上一封待確認"
  if not job.exists():
    atomic(job, message(account["to"],route,data))
  return "已排入待寄"


def main():
  from openpilot.common.params import Params
  from openpilot.common.hardware.hw import Paths
  os.umask(0o077)
  os.nice(12)
  params = Params()
  def flag(key):
    return params.get_bool("Ev6Mail"+key)
  def allowed():
    return (params.get_bool("IsOffroad") and flag("Enabled") and not params.get_bool("DisableLogging")
            and params.get_bool("Ev6ShadowEnabled"))
  def status(value):
    if params.get("Ev6MailStatus") != value:
      params.put("Ev6MailStatus", value, block=True)

  time.sleep(8)
  retry = 0
  while allowed():
    try:
      account = config(HOME)
      root = Path(Paths.log_root())
      folder = Path("/data/ev6_overtake")
      if flag("Test"):
        params.put_bool("Ev6MailTest", False, block=True)
        atomic(HOME/"test.queue", message(account["to"], "連線測試", None))
      if flag("Now"):
        params.put_bool("Ev6MailNow", False, block=True)
        last = HOME/"latest"
        if last.exists():
          status(prepare(HOME,root,folder,last.read_text(),account,allowed,False,True))
        else:
          status("尚無已記錄的 EV6 行程")
      for item in sorted(HOME.glob("*.route")):
        if not allowed() or not flag("Auto"):
          break
        result = prepare(HOME,root,folder,item.stem,account,allowed,flag("SoundOnly"))
        status(result)
        item.unlink()
      if time.monotonic() >= retry:
        jobs = [j for j in sorted(HOME.glob("*.queue")) if flag("Auto") or not j.name.startswith("auto-")]
        if jobs:
          retry = time.monotonic()+120
          outcome = deliver(jobs[0],account,allowed)
          status(outcome)
          if outcome == "已寄出":
            retry = time.monotonic()+10
        elif any(HOME.glob("*.uncertain")):
          status("寄送結果不明，請核對 Gmail 寄件備份")
        elif not params.get("Ev6MailStatus"):
          status("已設定，尚未測試")
    except error.HTTPError as exc:
      status("Google HTTP "+str(exc.code)+"，請檢查授權與配額")
    except InterruptedError:
      return
    except (ValueError, KeyError, FileNotFoundError, PermissionError):
      status("請檢查本機帳號檔、權限與行程資料")
    except Exception:
      status("連線或處理失敗，待確認")
    time.sleep(5)


if __name__ == "__main__":
  main()
