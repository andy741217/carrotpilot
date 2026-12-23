import io
from types import SimpleNamespace

from tools.ev6 import alerts, console_log


def test_lines_are_kept_without_colors(tmp_path):
  console_log.record(io.BytesIO(b"\x1b[31mhello\x1b[0m\r\n\r\nworld\n\xff\xfe\nlast"), tmp_path)
  text = (tmp_path / "console.log").read_bytes()
  assert b"hello\n" in text and b"world\n" in text and b"last\n" in text and b"\x1b" not in text


def test_size_stays_limited(tmp_path):
  console_log.record(io.BytesIO(b"x" * 99 + b"\n" + b"y" * 99 + b"\n" * 1 + (b"z" * 99 + b"\n") * 5000), tmp_path, max_bytes=10_000)
  files = list(tmp_path.iterdir())
  assert len(files) == console_log.OLD_FILES + 1
  assert sum(f.stat().st_size for f in files) < 10_500 * len(files)


def test_crash_is_found_once(tmp_path):
  crash = b"Traceback (most recent call last):\r\n  File \"a.py\", line 1\r\nValueError: bad\r\nafter\r\n"
  console_log.record(io.BytesIO(crash), tmp_path)
  found = alerts.tracebacks(tmp_path)
  assert len(found) == 1 and found[0][-1].endswith("ValueError: bad")


def message(t, kind, value):
  return SimpleNamespace(which=lambda: kind, logMonoTime=int(t * 1e9), **{kind: value})


def test_warning_with_what_was_going_on():
  watcher = alerts.Watcher(False)
  state = {"alertText1": "TAKE CONTROL", "alertText2": "x", "alertStatus": "userPrompt"}
  watcher.feed(message(1, "carState", SimpleNamespace(vEgo=25.0)))
  watcher.feed(message(1, "managerState", SimpleNamespace(processes=[SimpleNamespace(name="radard", shouldBeRunning=True, running=False)])))
  watcher.feed(message(2, "selfdriveState", SimpleNamespace(alertType="commIssue/softDisable", enabled=True, **state)))
  watcher.feed(message(3, "errorLogMessage", "not json"))
  watcher.feed(message(4, "selfdriveState", SimpleNamespace(alertType="commIssue/softDisable", enabled=False, **state)))
  watcher.feed(message(5, "selfdriveState", SimpleNamespace(alertType="laneChange/warning", enabled=False, **state)))
  assert len(watcher.found) == 1
  a = watcher.found[0]
  assert (a["speed"], a["seconds"], a["dropped"], a["stopped"], a["errors"]) == (90.0, 3.0, True, ["radard"], ["not json"])


def test_on_demand_messages_are_left_out():
  text = ('{"msg": {"event": "commIssue", "error": true, "not_alive": ["alertDebug"], '
          '"not_freq_ok": ["deviceState", "alertDebug"]}, "ctx": {"daemon": "selfdrived"}}')
  assert alerts.short_error(text) == "selfdrived: event=commIssue not_freq_ok=deviceState"
