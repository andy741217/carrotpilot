import json
import tempfile
import unittest
from pathlib import Path

from openpilot.system.mapweb import overtake_recorder as R
from openpilot.system.mapweb.shadow_log import Daily, LABEL, Options, read_days, report, trim


class ShadowSettingsTest(unittest.TestCase):
  def test_form(self):
    root = Path(__file__).parents[2] / "openpilot"
    data = json.loads((root / "sunnypilot/sunnylink/settings_ui.json").read_text())
    params = (root / "common/params_keys.h").read_text()
    for suffix in (*LABEL, "Enabled", "Clips", "Limit", "Daily"):
      key = "Ev6Shadow" + suffix
      self.assertIn(f'"{key}"', params)
      self.assertEqual(json.dumps(data).count(f'"key": "{key}"'), 1)

  def test_filter_without_clips(self):
    with tempfile.TemporaryDirectory() as folder:
      opts = Options()
      opts.daily, opts.clips = True, False
      opts.groups = {"Lane"}
      r = R.Recorder(folder, options=opts)
      step = dict(v=30, signal=True, wanted=True, near_line=True, cars=[], moved=0, brake=False)
      for t in (0, 0.2, 0.4, 0.8, 1):
        r.take(t, dict(step, t=t))
      self.assertEqual(list(read_days(folder).values()), [{"Lane": 1}])
      self.assertIsNone(r.event)
      self.assertFalse(r.ring)
      self.assertEqual(R.names(folder), [])

  def test_disabled(self):
    with tempfile.TemporaryDirectory() as folder:
      opts = Options()
      opts.groups.clear()
      r = R.Recorder(folder, options=opts)
      for t in (0, 1, 2):
        r.take(t, dict(v=30, signal=True, t=t, wanted=True, near_line=True, cars=[], moved=0, brake=False))
      self.assertFalse(read_days(folder))
      self.assertIsNone(r.event)

  def test_days(self):
    with tempfile.TemporaryDirectory() as folder:
      log = Daily(Path(folder))
      log.count(16*3600-1, ["across"])
      log.count(16*3600, ["queue"])
      self.assertEqual(read_days(folder)["1970-01-02"]["Queue"], 1)
      Daily(Path(folder)).count(16*3600+1, ["queue"])
      self.assertIn("鄰車回堵  2", report(folder).decode())
      for i in range(2, 40):
        log.count(i*86400, ["scooter"])
      self.assertEqual(len(read_days(folder)), 30)

  def test_trim(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder)
      for name in ("1800000000.json.gz", "1800000001-t.json.gz", "keep"):
        (path / name).write_bytes(b"123")
      trim(path, R.names(path), 4)
      self.assertEqual(R.names(path), ["1800000001-t.json.gz"])
      self.assertTrue((path / "keep").exists())
