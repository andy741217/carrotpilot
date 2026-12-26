import json
import unittest
from types import SimpleNamespace

from tools.ev6.diagnostics import Diagnostics


def frame(data, src=2, addr=0x1EA):
  return SimpleNamespace(address=addr, src=src, dat=data)


class TestDiagnostics(unittest.TestCase):
  def test_classification(self):
    for code, value in [('A', 10 << 46 | 20 << 75), ('B', 10 << 46), ('C', 4 << 72), ('D', None)]:
      with self.subTest(code=code):
        d = Diagnostics()
        for i in range(20):
          d.add(i * 50_000_000, [frame((value or 0).to_bytes(32, 'little'), 128 if value is None else 2)])
        self.assertTrue(d.report()['result'].startswith(code))

  def test_bad_or_sparse(self):
    for data in (b'', bytes([255])*32, bytes(32)):
      d = Diagnostics()
      d.add(0, [frame(data)])
      self.assertIn('不足', d.report()['result'])

  def test_time_alignment(self):
    d = Diagnostics()
    data = (120 << 46 | 32 << 64 | 1 << 72).to_bytes(32, 'little')
    d.add(10, [frame(data), frame(data, 128), frame(data, 194), frame(bytes(8), 0, 0x380)])
    d.add(2_000_000_010, [frame(bytes(32)), frame(bytes([1])*8, 0, 0x380)])
    report = json.loads(json.dumps(d.report()))
    self.assertEqual(report['coverage']['left_both'], 1)
    self.assertEqual(report['counts']['drv_gaps'], 1)
    self.assertEqual(report['counts']['rejected'], 1)
    self.assertEqual(report['timeline'][0]['drv_left_lat'], -3.2)
    self.assertEqual(report['timeline'][0]['drv_left_m'], 12)
    self.assertEqual(report['timeline'][1]['second'], 2)
    self.assertEqual(report['navigation']['bus0 / 0x380']['changes'], 1)

  def test_v2_inventory(self):
    d = Diagnostics()
    d.add(0, [frame(b'a'), frame(b'a', 128), frame(b'a', 192)])
    d.add(200_000_000, [frame(b'b')])
    rx, tx, rejected = d.report()['inventory']
    self.assertEqual((rx['hz'], rx['changes'], rx['gaps150ms']), (5, 1, 1))
    self.assertEqual((tx['src'], rejected['src']), (128, 192))
    self.assertIsNone(tx['hz'])
    self.assertEqual(d.report()['mode'], '未知')

  def test_v2_firmware_and_modes(self):
    d = Diagnostics()
    fw = SimpleNamespace(ecu='test', address=1, fwVersion=b'\x00SW 12345-A0000')
    cp = SimpleNamespace(carFw=[fw], openpilotLongitudinalControl=True)
    d.params(cp, False)
    d.params(cp, False)
    d.control(SimpleNamespace(latActive=True, longActive=False))
    report = d.report()
    self.assertEqual(report['controls']['longitudinal'], 0)
    self.assertEqual(report['mode'], 'OP Long')
    self.assertEqual(len(report['firmware']), 1)
    self.assertEqual(report['firmware'][0]['partCandidates'], ['12345-A0000'])
    cp.openpilotLongitudinalControl = False
    d.params(cp, False)
    self.assertEqual(d.report()['mode'], '混合')
