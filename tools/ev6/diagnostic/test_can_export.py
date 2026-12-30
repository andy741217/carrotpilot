import csv
import io
import json
import unittest
import zipfile
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch

import server
from can_export import UNKNOWN, Catalog, bundle


def drive(seconds=30):
  """100 states a second; 0x7F1 has no definition: byte 3 is the speed, bit 5 of byte 4 the left blinker, bytes 0 to 2 checksum and counter"""
  yield Obj(which=lambda: "initData", logMonoTime=0, initData=Obj(gitBranch="test", gitCommit="0123456789"))
  for i in range(seconds * 100):
    t = int(1e9 + i * 1e7)
    speed, blink = 10 + 8 * ((i // 100) % 7), (i // 300) % 2 == 1
    yield Obj(which=lambda: "carState", logMonoTime=t, carState=Obj(vEgo=speed, aEgo=0.0, steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0,
              brakePressed=False, gasPressed=False, leftBlinker=blink, rightBlinker=False, doorOpen=False, seatbeltUnlatched=False, steeringPressed=False))
    if i % 5 == 0:
      n = i // 5 % 256
      frames = [Obj(address=0x7F1, src=0, dat=bytes([n * 7 % 256, n * 3 % 256, n, speed, 32 * blink, 9, 0, 0])),
                Obj(address=0x7F2, src=0, dat=b"\x01\x02"), Obj(address=0x7F1, src=128, dat=bytes(8)),
                Obj(address=0x125, src=0, dat=bytes([0, 0, n, 100, 0, 5]) + bytes(10))]
      yield Obj(which=lambda: "can", logMonoTime=t, can=frames)


class TestCanExport(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.catalog = Catalog()
    cls.catalog.add_segment(drive())
    cls.report = cls.catalog.report()
    cls.items = {(x["id"], x["bus"]): x for x in cls.report["items"]}

  def test_every_id_is_there(self):
    self.assertEqual(set(self.items), {("0x7F1", 0), ("0x7F2", 0), ("0x7F1", 128), ("0x125", 0)})

  def test_without_definition(self):
    x = self.items["0x7F1", 0]
    self.assertEqual((x["group"], x["name"], x["check"], x["frames"], x["hz"]), (UNKNOWN, "", 3, 600, 20.0))
    self.assertEqual(x["table"][3][:2], [10, 58])
    self.assertEqual(x["table"][4][3], "00100000")
    hints = {(where, what) for where, what, _ in x["hints"]}
    self.assertIn(("byte 3", "車速"), hints)
    self.assertIn(("byte 4 的 bit 5", "左方向燈"), hints)
    self.assertEqual(self.items["0x7F2", 0]["kind"], "這趟沒變過")

  def test_with_definition(self):
    x = self.items["0x125", 0]
    self.assertEqual((x["group"], x["name"], x["trust"]), ("方向盤與轉向", "STEERING_SENSORS", "正式"))
    signals = {s[0]: s for s in x["signals"]}
    self.assertAlmostEqual(signals["STEERING_ANGLE"][6], 10.0, places=3)

  def test_files(self):
    html, zipped = bundle(self.catalog)
    data = html.split('<script type="application/json" id="data">')[1].split("</script>")[0]
    self.assertEqual(len(json.loads(data)["items"]), 4)
    with zipfile.ZipFile(io.BytesIO(zipped)) as z:
      self.assertEqual(len(z.namelist()), 5)
      rows = list(csv.reader(io.StringIO(z.read("1_訊息清單.csv").decode("utf-8-sig"))))
    self.assertEqual(len(rows), 5)
    self.assertEqual({len(r) for r in rows}, {len(rows[0])})


class TestServer(unittest.TestCase):
  def test_export(self):
    params = Mock()
    params.get_bool.return_value = True
    viewer = server.Viewer(params)
    self.addCleanup(viewer.forget)
    with patch("server.drives", return_value={"sample": [__file__]}), patch("server.subprocess.Popen") as start:
      viewer.page("", "../")
      start.assert_not_called()
      job = start.return_value
      job.poll.return_value = None
      self.assertIn("分析中", viewer.page("", "sample"))
      self.assertIsNone(viewer.export("CAN.html"))
      folder = server.Path(viewer.folder.name)
      (folder / "CAN.html").write_text("ready")
      viewer.file.write(b"CAN_READY\n")
      job.poll.return_value = job.returncode = 0
      self.assertIn("/can/CAN.zip", viewer.page(""))
      self.assertEqual(viewer.export("CAN.html")[1], b"ready")
      self.assertIsNone(viewer.export("../../etc/passwd"))
      params.get_bool.return_value = False
      viewer.tick()
      self.assertFalse(folder.exists())
      self.assertIsNone(viewer.export("CAN.html"))


if __name__ == "__main__":
  unittest.main()
