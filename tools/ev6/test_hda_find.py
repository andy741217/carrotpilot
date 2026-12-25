"""Offline tests for the search of recorded drives with HDA."""
import contextlib
import io
import sys
import unittest
from unittest import mock

from tools.ev6 import hda_find
from tools.ev6.test_nav_check import can, cluster

NAVI, NONE = (0x4A3, bytes.fromhex("41649a0940000100"), 1), (0x4A3, bytes.fromhex("0000000800000000"), 1)
OFF = [can((0x1E0, cluster(0), 1), NONE)]
ON = [can(NONE), *OFF, can((0x1E0, cluster(2), 1), NAVI), can((0x1E0, cluster(2), 1), NAVI)]
OURS = [can((0x1E0, cluster(0), 1), (0x1E0, cluster(2), 129))]  # openpilot's own HDA icon


class TestFind(unittest.TestCase):
  def find(self, *drives):
    out, read = io.StringIO(), mock.Mock(side_effect=drives)
    with contextlib.redirect_stdout(out):
      states = hda_find.search([("KIA_EV6", f"a/b/{i}") for i in range(len(drives))], read)
    return states, out.getvalue(), read.call_count

  def test_only_the_car_s_own_hda(self):
    states, text, _ = self.find(OFF, OURS, [], ON)
    self.assertEqual(states, {"沒亮": 2, "沒有 0x1E0": 1, "亮過": 1})
    self.assertIn("★ a/b/3 亮 67%", text)
    on, off = text.split("HDA 亮時")[1].split("HDA 沒亮時")
    self.assertIn("x2 41649a0940000100 LinkClass=1", on)
    self.assertIn("x1 0000000800000000 LinkClass=0", off)

  def test_when_to_stop(self):
    self.assertEqual(self.find(*[ON] * 9)[2], hda_find.FIND)
    self.assertEqual(self.find(*[OFF] * 99)[2], hda_find.LOOK)
    states, text, count = self.find(*[OSError("no network")] * 9)
    self.assertEqual(count, 5)
    self.assertIn("有連上網路", text)

  def test_what_changed_when_hda_came_on(self):
    cruise, lfa_off = (0x1A0, (1 << 68).to_bytes(32, "little"), 1), (0x1E0, bytes(16), 1)
    position = (0x4B4, bytes.fromhex("0d000140004d94a5"), 1)
    ramp = (0x4A3, bytes.fromhex("8241480b3e000000"), 1)
    freeway = (0x4A3, bytes.fromhex("8141480b3e000000"), 1)
    def at(t, *frames):
      return can(*frames, t=int(t * 1e9) + 1)
    drive = [at(0, cruise, position, ramp, lfa_off), at(1, (0x1E0, cluster(0), 1)), at(20, freeway), at(20.5, (0x1E0, cluster(0), 1)),
             at(21, (0x1E0, cluster(2), 1), (0x1E0, cluster(0), 129)), at(22, (0x4B9, b"\xff" * 8, 1), (0x1E0, cluster(2), 1))]
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      found = hda_find.search_changes([("KIA_EV6", n) for n in ("x/r/0", "x/r/1", "y/r/0")], mock.Mock(side_effect=[[at(0, cruise)], drive]))
    text = out.getvalue()
    self.assertEqual(found, 1)
    self.assertIn("★ 2. KIA_EV6 y/r/0\n  第 21.0 秒 HDA 亮起", text)  # x has no such message: its second one is not read
    self.assertIn("-1.0s 0x4A3 8241480b3e000000 → 8141480b3e000000\n    +0.0s HDA 0 → 2\n", text)
    self.assertNotIn("ffff", text)
    self.assertNotIn("LFA 0 → 2", text)  # long before
    self.assertIn("道路等級=1 巡航=有 LFA=有 位置=有：亮 0，沒亮 0", text)
    self.assertIn("KIA_EV6 y/r/0 0x4A3 8141480b3e000000", text)

  def test_platforms_and_addresses(self):
    from opendbc.car.hyundai.values import CAR
    from openpilot.tools.lib import comma_car_segments, logreader
    self.assertLessEqual(set(hda_find.PLATFORMS), {str(c) for c in CAR})
    database = {p: ["d/r1/0", "d/r2/12"] for p in hda_find.PLATFORMS}
    with mock.patch.object(comma_car_segments, "get_comma_car_segments_database", return_value=database), \
         mock.patch.object(comma_car_segments, "get_url", side_effect=lambda r, s: f"{r}#{s}") as get_url, \
         mock.patch.object(logreader, "LogReader", return_value=OFF), mock.patch.object(sys, "path", list(sys.path)), mock.patch.object(sys, "argv", ["hda_find"]), \
         contextlib.redirect_stdout(io.StringIO()) as out:
      hda_find.main()
    self.assertEqual({c.args for c in get_url.call_args_list}, {("d/r1", "0"), ("d/r2", "12")})
    self.assertIn("總結：沒亮 6 段", out.getvalue())


if __name__ == "__main__":
  unittest.main()
