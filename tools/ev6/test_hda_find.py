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

  def test_platforms_and_addresses(self):
    from opendbc.car.hyundai.values import CAR
    from openpilot.tools.lib import comma_car_segments, logreader
    self.assertLessEqual(set(hda_find.PLATFORMS), {str(c) for c in CAR})
    database = {p: ["d/r1/0", "d/r2/12"] for p in hda_find.PLATFORMS}
    with mock.patch.object(comma_car_segments, "get_comma_car_segments_database", return_value=database), \
         mock.patch.object(comma_car_segments, "get_url", side_effect=lambda r, s: f"{r}#{s}") as get_url, \
         mock.patch.object(logreader, "LogReader", return_value=OFF), mock.patch.object(sys, "path", list(sys.path)), \
         contextlib.redirect_stdout(io.StringIO()) as out:
      hda_find.main()
    self.assertEqual({c.args for c in get_url.call_args_list}, {("d/r1", "0"), ("d/r2", "12")})
    self.assertIn("總結：沒亮 6 段", out.getvalue())


if __name__ == "__main__":
  unittest.main()
