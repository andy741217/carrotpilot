import unittest
from unittest.mock import Mock, patch

import server


class TestViewer(unittest.TestCase):
  def test_gate(self):
    params = Mock()
    params.get_bool.return_value = False
    viewer = server.Viewer(params)
    with patch("server.drives") as drives:
      self.assertIn("Offroad", viewer.page("sample"))
      drives.assert_not_called()
    params.get_bool.assert_called_with("IsOffroad")

  def test_drive_and_cancel(self):
    params = Mock()
    params.get_bool.return_value = True
    viewer = server.Viewer(params)
    self.addCleanup(viewer.stop)
    with patch("server.drives", return_value={"sample": [__file__]}), patch("server.subprocess.Popen") as start:
      viewer.page("../")
      start.assert_not_called()
      job = start.return_value
      job.poll.return_value = None
      self.assertIn("分析中", viewer.page("sample"))
      viewer.file.write(b'EV6_REPORT {"timeline": [], "counts": {}, "coverage": {}}\n')
      job.poll.return_value = job.returncode = 0
      self.assertIn('id="ev6data"', viewer.page(""))
      job.poll.return_value = None
      viewer.page("sample")
      params.get_bool.return_value = False
      viewer.tick()
      job.kill.assert_called_once()
      self.assertFalse(viewer.body)
