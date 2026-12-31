"""Offline tests for the log of the lanes that the car sees, and for the check of the map of HERE"""
import contextlib
import gzip
import io
import json
import math
import tempfile
import threading
import unittest
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from openpilot.system.mapweb import lane_log
from tools.ev6 import here_check


class TestLaneLog(unittest.TestCase):
  def setUp(self):
    root = tempfile.TemporaryDirectory()
    self.addCleanup(root.cleanup)
    self.root = Path(root.name)

  def drive(self, log, metres, speed=10.0, paint=(("double", True), ("dashed", False)), lane=0.1, start=0):
    own = SimpleNamespace(seen=(2, 1, 0, -1.6), shift=-3.2)
    for i in range(start, start + metres):
      log.add((23.0 + math.degrees(i / 6378137.0), 120.2, 0.0), speed, lane, paint, 4.0, own, "台江大道,一段")

  def test_a_line_every_few_metres(self):
    log = lane_log.LaneLog(self.root / "lanes")
    self.drive(log, 600)
    self.drive(log, 1, speed=0.0)
    lines = next((self.root / "lanes").glob("*.csv")).read_text().splitlines()
    self.assertEqual(lines[0].split(","), list(lane_log.FIELDS))
    self.assertTrue(98 <= len(lines) - 1 <= 120, len(lines))
    self.assertEqual(lines[1].split(",")[5:], ["0.10", "wy", "d", "4.0", "-3.20", "2", "1", "0", "-1.60", "台江大道 一段"])
    self.drive(log, 600, paint=(None, None), lane=None, start=1000)
    self.assertEqual(log.lines, [])

  def test_the_oldest_go_first_and_a_full_disk_stops_it(self):
    folder = self.root / "lanes"
    folder.mkdir()
    (folder / "20200101.csv").write_text("x" * 1000)
    with mock.patch.object(lane_log, "MOST", 500):
      log = lane_log.LaneLog(folder)
      self.drive(log, 600)
    self.assertFalse((folder / "20200101.csv").exists())
    (self.root / "file").write_text("")
    said = []
    log = lane_log.LaneLog(self.root / "file", said.append)
    self.drive(log, 2000)
    self.assertEqual((log.broken, len(said)), (True, 1))


class TestHereCheck(unittest.TestCase):
  def test_tiles(self):
    # the example of HERE: 180 degrees / 2^level, from the south west
    for kind in range(1, 6):
      level = kind + 8
      for tile in here_check.tiles(23.03, 120.19, kind):
        y, x = divmod(tile, 2 * 2 ** level)
        size = 180 / 2 ** level
        self.assertLess(abs((y + 0.5) * size - 90 - 23.03), size / 2 + 0.03)
        self.assertLess(abs((x + 0.5) * size - 180 - 120.19), size / 2 + 0.03)
    self.assertLess(sum(len(here_check.tiles(23.03, 120.19, kind)) for kind in range(1, 6)) * len(here_check.LAYERS), here_check.MOST_CALLS)

  def test_all_of_it(self):
    asked = []

    def answer(url, timeout):
      asked.append(url)
      return io.BytesIO(json.dumps({"Tiles": [{"Rows": [{"LINK_ID": "1", "LANE_TYPE": "1", "EMPTY": None}]}]}).encode())
    with tempfile.TemporaryDirectory() as root, contextlib.redirect_stdout(io.StringIO()) as said, \
         mock.patch.multiple(here_check, KEY_FILE=Path(root) / "key", OUT_FILE=Path(root) / "out.json.gz", LANE_FOLDER=Path(root) / "lanes", share=mock.Mock(),
                             ours=mock.Mock(return_value=[])), \
         mock.patch.object(here_check.getpass, "getpass", return_value="k" * 43), mock.patch.object(here_check.urllib.request, "urlopen", answer), \
         mock.patch("sys.argv", ["here_check.py", "23.03", "120.19"]):
      here_check.main()
      data = gzip.open(Path(root) / "out.json.gz", "rt").read()
      self.assertEqual((Path(root) / "key").stat().st_mode & 0o777, 0o600)
    self.assertTrue(asked and all("k" * 43 in url for url in asked))
    self.assertNotIn("k" * 43, data + said.getvalue())
    self.assertEqual(len(json.loads(data)["here"]["LANE_FC1"]), len(here_check.tiles(23.03, 120.19, 1)))
    self.assertIn("LANE_TYPE: 100%", said.getvalue())
    self.assertIn("EMPTY: 0%", said.getvalue())

  def test_without_here(self):
    with tempfile.TemporaryDirectory() as root, contextlib.redirect_stdout(io.StringIO()) as said, \
         mock.patch.multiple(here_check, KEY_FILE=Path(root) / "key", OUT_FILE=Path(root) / "out.json.gz", LANE_FOLDER=Path(root) / "lanes", share=mock.Mock(),
                             ours=mock.Mock(return_value=[])), \
         mock.patch.object(here_check, "key", side_effect=AssertionError), mock.patch.object(here_check, "fetch", side_effect=AssertionError), \
         mock.patch("sys.argv", ["here_check.py", "--no-here", "23.03", "120.19"]):
      with self.assertRaises(SystemExit):
        here_check.main()  # nothing seen yet
      (Path(root) / "lanes").mkdir()
      (Path(root) / "lanes" / "20270101.csv").write_text("time,lat,lon\n" + "1,23.03,120.19\n" * 200)
      here_check.main()
      self.assertIn("20270101.csv", json.loads(gzip.open(Path(root) / "out.json.gz", "rt").read())["seen"])
      here_check.share.assert_called_once()
    self.assertIn("200 筆車道，大約 1.0 公里", said.getvalue())

  def test_a_refused_key(self):
    refused = here_check.urllib.error.HTTPError("", 401, "", {}, io.BytesIO(("bad " + "k" * 43).encode()))
    with mock.patch.object(here_check.urllib.request, "urlopen", side_effect=refused), self.assertRaises(SystemExit) as stop:
      here_check.fetch("LANE_FC1", 1, "k" * 43)
    self.assertIn("401", str(stop.exception))
    self.assertNotIn("k" * 43, str(stop.exception))

  def test_the_phone_gets_only_this_file(self):
    with tempfile.TemporaryDirectory() as root, contextlib.redirect_stdout(io.StringIO()), mock.patch.object(here_check, "PORT", 18101):
      path = Path(root) / "out.json.gz"
      path.write_bytes(b"hello")
      thread = threading.Thread(target=here_check.share, args=(path,), daemon=True)
      thread.start()
      for _ in range(50):
        try:
          with self.assertRaises(urllib.error.HTTPError) as wrong:
            urllib.request.urlopen("http://127.0.0.1:18101/key", timeout=5)
          break
        except urllib.error.URLError:
          threading.Event().wait(0.1)
      self.assertEqual(wrong.exception.code, 404)
      self.assertEqual(urllib.request.urlopen("http://127.0.0.1:18101/out.json.gz", timeout=5).read(), b"hello")
      thread.join(10)
      self.assertFalse(thread.is_alive())


if __name__ == "__main__":
  unittest.main()
