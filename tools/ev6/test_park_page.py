"""The steps of a parking on the device's own screen: what it reads, and that every letter is there. Needs raylib, but no display"""
import json
import os
import tempfile
import unittest
from unittest import mock

from openpilot.system.mapweb.park_screen import EVERY, ParkScreen

try:
  from openpilot.selfdrive.ui.mici.onroad import park_page as page
except ImportError:
  page = None


def told(stage="kept", say="方框記住了", hint="", ready=False):
  return {"stage": stage, "say": say, "hint": hint, "ready": ready, "id": 1, "side": 1, "picture": {"space": [[1, 2], [1, -3], [-1, -3], [-1, 2]], "way": []}}


@unittest.skipIf(page is None, "no raylib")
class TestParkPage(unittest.TestCase):
  def setUp(self):
    self.folder = tempfile.TemporaryDirectory()
    self.addCleanup(self.folder.cleanup)
    self.path = os.path.join(self.folder.name, "page")
    self.screen, self.source = ParkScreen(self.path), page.Source(self.path)

  def test_there_while_a_parking_is(self):
    self.assertIsNone(self.source.update(100.0))
    self.screen.show(None, 100.1)
    self.assertFalse(os.path.exists(self.path))
    self.screen.show(told(), 100.2)
    self.assertEqual(self.source.update(100.3)["say"], "方框記住了")
    self.screen.show(None, 100.4)
    self.assertIsNone(self.source.update(100.5))

  def test_gone_when_the_server_is(self):
    self.screen.show(told(), 100.0)
    self.assertIsNotNone(self.source.update(101.0))
    self.assertIsNone(self.source.update(100.1 + page.FRESH))

  def test_the_end_stays_for_a_while(self):
    for i in range(300):
      self.screen.show(told("end", "踩煞車"), 100.0 + 0.1 * i)
      there = self.source.update(100.01 + 0.1 * i) is not None
      if abs(0.1 * i - page.ENDED) > 0.3:
        self.assertEqual(there, 0.1 * i < page.ENDED, i)
    self.screen.show(told(), 140.0)
    self.assertIsNotNone(self.source.update(140.1))

  def test_damaged(self):
    for text in ("", "{", "[]", "3", '{"time": 100}', '{"time": 100, "guide": {"stage": "back"}}', '{"time": "x", "guide": null}'):
      with open(self.path, "w") as f:
        f.write(text)
      self.source.looked = -1e9
      self.assertIsNone(self.source.update(100.0), text)

  def test_written_seldom_but_at_once_when_it_changes(self):
    with mock.patch.object(json, "dump", wraps=json.dump) as dump:
      for i in range(20):
        self.screen.show(told(), 100.0 + i * EVERY / 4)
      self.assertLessEqual(dump.call_count, 7)
      before = dump.call_count
      self.screen.show(told(say="停，踩煞車"), 100.0 + 19.1 * EVERY / 4)
      self.assertEqual(dump.call_count, before + 1)

  def test_steps(self):
    self.assertEqual([page.step_of(g) for g in (told(), told(say="方向盤先回正"), told(ready=True), told("ahead"), told("back"), told("done"), told("end"))],
                     [1, 2, 3, 4, 4, 5, None])
    self.assertTrue(page.must_stop(told("back", "停，踩煞車")) and page.must_stop(told("back", "停！踩煞車")) and page.must_stop(told("end")))
    self.assertFalse(page.must_stop(told("back", "慢慢倒車")) or page.must_stop(told("kept", "停，踩住煞車")))

  def test_wrap(self):
    self.assertEqual(page.wrap("一二三，四五", 3, len), ["一二三，", "四五"])
    self.assertEqual(page.wrap("", 3, len), [""])


if __name__ == "__main__":
  unittest.main()
