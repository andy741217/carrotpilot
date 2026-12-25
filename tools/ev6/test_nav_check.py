"""Offline tests for the HDA check and its page."""
import http.client
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

from tools.ev6 import nav_check
from tools.ev6.test_mapweb import server


def can(*frames, t=1):
  return Obj(which=lambda: "can", logMonoTime=t, can=[Obj(address=a, dat=d, src=s) for a, d, s in frames])


def cluster(hda):
  return (hda << 30 | 2 << 47).to_bytes(16, "little")


class TestReport(unittest.TestCase):
  def test_the_adas_ecu_and_our_own_messages_are_apart(self):
    stats = nav_check.Stats()
    init = Obj(which=lambda: "initData", initData=Obj(gitBranch="hda-freeway"))
    ours, theirs = (1 << 72 | 1 << 184).to_bytes(32, "little"), (1 << 72).to_bytes(32, "little")
    stats.add_file([init, can((0x1E0, cluster(0), 2), (0x1E0, cluster(2), 128), (0x1EA, theirs, 2), (0x1EA, ours, 128)),
                    can((0x4B9, bytes.fromhex("0000808931300100"), 130), t=int(2e9))])
    text = "\n".join(stats.report())
    self.assertIn("HDA：沒開（0.0%", text)
    self.assertIn("分支 hda-freeway", text)
    self.assertIn("道路等級=1 道路型態=1 車道=3", text)
    self.assertIn("bus2: 左前 100.0% 右前 0.0% 左後 0.0% 右後 0.0%", text)
    self.assertIn("bus128: 左前 100.0% 右前 0.0% 左後 0.0% 右後 100.0%", text)
    stats.add_file([can((0x1E0, cluster(2), 2))])
    self.assertIn("HDA：有開（50.0%", stats.report()[0])

  def test_who_pressed_lfa(self):
    stats = nav_check.Stats()
    def key(down):
      return (down << 23).to_bytes(8, "little")
    def camera(down):
      return (down << 56).to_bytes(16, "little")
    state = Obj(which=lambda: "carState", carState=Obj(vEgo=25.0))
    control = Obj(which=lambda: "carControl", carControl=Obj(enabled=False, latActive=True, longActive=False))
    scc = (1 << 66).to_bytes(32, "little")
    stats.add_file([state, control] + [can((0x1CF, key(0), 0), (0x1CF, key(d), 130), (0x50, camera(0), 1), (0x1A0, scc, 2)) for d in (0, 1, 1, 0, 1)])
    text = "\n".join(stats.report())
    for line in ("方向盤 LFA 鍵 bus0: 0 次", "方向盤 LFA 鍵 bus130: 2 次", "鏡頭轉送的 LFA 鍵 0x50 bus1: 0 次", "最高車速 90，車速 80 以上 100%",
                 "OP 巡航 0%，OP 轉向 100%，OP 加減速 0%", "主開關 100%，巡航中 0%"):
      self.assertIn(line, text)

  def test_the_needs_of_hda_at_the_same_time(self):
    stats = nav_check.Stats()
    cruise = (1 << 68).to_bytes(32, "little")
    freeway, segment = bytes.fromhex("41649a0940000100"), bytes.fromhex("0000808931300100")
    lfa_off = bytes(16)
    stats.add_file([can((0x1E0, cluster(0), 2)), can((0x1A0, cruise, 2), (0x4A3, freeway, 130), (0x4B9, segment, 130), (0x4B9, b"\xff" * 8, 130)),
                    can((0x1E0, cluster(0), 2)), can((0x1E0, lfa_off, 2)), can((0x1E0, cluster(0), 2))])
    self.assertIn("巡航 75%，LFA 75%，0x4A3 高速公路 75%，0x4B9 高速公路 75%，全部同時 75%", "\n".join(stats.report()))

  def test_which_trial_brought_hda(self):
    stats = nav_check.Stats()
    cruise = (0x1A0, (1 << 68).to_bytes(32, "little"), 2)
    reset, here, ahead = [(0x4B9, bytes.fromhex(d), 130) for d in ("0000808931300100", "0000018931300100", "cc0701a941340000")]
    germany, usa, ukraine = [(0x4A3, bytes.fromhex(d), 130) for d in ("416414093e000000", "4164480b3e000000", "4164240b3e000000")]
    trials = [(germany, here), (germany, ahead), (usa, ahead), (ukraine, ahead)]
    events, t = [], 0
    for i, frames in enumerate(trials):
      for second in range(40):
        t += int(1e9)
        hda = 2 if (i, second) >= (1, 3) and i == 1 or i == 3 and second >= 20 else 0
        events.append(can(cruise, reset, *frames, (0x1E0, cluster(hda), 2), t=t))
    stats.add_file(events)
    text = "\n".join(stats.report())
    none = "：先知道高速公路再開巡航 0 次（LFA 和曲線都有 0 次），條件全到 "
    for line in (f"第 1 組 德國＋腳下路段{none}40 秒，HDA 亮 0 秒", f"第 2 組 德國{none}40 秒，HDA 亮 37 秒", f"第 3 組 美國{none}40 秒，HDA 亮 0 秒",
                 f"第 4 組 韓國{none}0 秒，HDA 亮 0 秒", f"第 5 組 烏克蘭{none}40 秒，HDA 亮 20 秒",
                 "★ HDA 亮起時是第 2 組 德國（剛換組不到 5 秒，也可能是前一組：第 1 組 德國＋腳下路段）", "★ HDA 亮起時是第 5 組 烏克蘭\n"):
      self.assertIn(line, text)
    self.assertNotIn("其他", text)

  def test_cruise_on_after_the_freeway_was_known(self):
    def scc(on):
      return (0x1A0, (on << 68).to_bytes(32, "little"), 2)
    here, usa = (0x4B9, bytes.fromhex("cc0701a941340000"), 130), (0x4A3, bytes.fromhex("4164480b3e000000"), 130)
    curve = (0x4BA, bytes.fromhex("c1078102ca07206c"), 130)
    road, state = (0x4A3, bytes.fromhex("0000000800000000"), 130), (0x1E0, cluster(0), 2)
    stats = nav_check.Stats()
    stats.add_file([can(*frames, state, t=int(t * 1e9)) for t, frames in (
      (1, (scc(0), here, usa)), (3, (scc(1), usa)), (4, (scc(1), usa)), (5, (scc(0), usa)), (5.5, (curve, usa)), (6, (scc(1), usa)),
      (7, (scc(0), road)), (8, (scc(0), usa)), (8.5, (scc(1), usa)))])  # the last one too soon
    self.assertIn("第 3 組 美國：先知道高速公路再開巡航 2 次（LFA 和曲線都有 1 次）", "\n".join(stats.report()))

  def test_trials_are_those_of_the_car_code(self):
    from opendbc.car.hyundai.hyundaicanfd import FREEWAY_TRIALS
    self.assertEqual(tuple(nav_check.TRIALS), tuple((info, segments[-1]) for info, segments in FREEWAY_TRIALS))

  def test_nothing_recorded(self):
    self.assertIn("沒有任何 CAN 資料", nav_check.Stats().report()[-1])


class TestPage(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    for name in ("0001--aa--0", "0001--aa--10", "0001--aa--2", "0002--bb--0"):
      (Path(folder.name) / name).mkdir()
      (Path(folder.name) / name / "rlog.zst").touch()
    self.found = nav_check.drives(folder.name)
    self.onroad = False
    self.check = server.DriveCheck(Obj(get_bool=self.get_bool))
    self.check.COMMAND = [sys.executable, "-c", "import sys; print('<b>', sys.argv[1])"]
    patch = mock.patch.object(nav_check, "drives", lambda: self.found)
    patch.start()
    self.addCleanup(patch.stop)
    self.http = server.Server(("127.0.0.1", 0), server.make_handler(None, None, self.check))
    threading.Thread(target=self.http.serve_forever, daemon=True).start()
    self.addCleanup(self.http.server_close)
    self.addCleanup(self.http.shutdown)

  def get_bool(self, key):
    keys = (Path(__file__).resolve().parents[2] / "openpilot/common/params_keys.h").read_text()
    self.assertIn(f'{{"{key}", ', keys)  # Params refuses names that are not in this list
    self.assertEqual(key, "IsOffroad")
    return not self.onroad

  def test_errors_are_shown(self):
    self.found = None
    status, body = self.get("/hda")
    self.assertEqual(status, 200)
    self.assertIn("HDA 檢查出錯", body)

  def get(self, path, host=None):
    connection = http.client.HTTPConnection("127.0.0.1", self.http.server_address[1], timeout=5)
    connection.request("GET", path, headers={"Host": host} if host else {})
    answer = connection.getresponse()
    body = answer.read().decode()
    connection.close()
    return answer.status, body

  def test_segments_in_order(self):
    self.assertEqual([Path(p).parent.name for p in self.found["0001--aa"]], ["0001--aa--0", "0001--aa--2", "0001--aa--10"])

  def test_check_a_drive(self):
    self.assertIn("/hda?drive=0001--aa", self.get("/hda")[1])
    self.get("/hda?drive=0001--aa")
    for _ in range(100):
      if not self.check.running:
        break
      time.sleep(0.05)
    self.assertIn("&lt;b&gt; 0001--aa", self.get("/hda")[1])

  def test_a_crash_is_shown(self):
    self.check.COMMAND = [sys.executable, "-c", "raise SystemExit(3)"]
    self.get("/hda?drive=0001--aa")
    for _ in range(100):
      if not self.check.running:
        break
      time.sleep(0.05)
    self.assertIn("代碼 3", self.get("/hda")[1])

  def test_refused(self):
    self.get("/hda?drive=../etc")
    self.assertEqual(self.check.drive, "")
    self.onroad = True
    body = self.get("/hda?drive=0001--aa")[1]
    self.assertIn("現在不能檢查", body)
    self.assertNotIn("drive=", body)  # nothing to tap that would do nothing
    self.assertEqual(self.check.drive, "")
    self.assertEqual(self.get("/hda", "evil.example")[0], 403)


if __name__ == "__main__":
  unittest.main()
