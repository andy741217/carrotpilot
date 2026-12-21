import unittest

from openpilot.system.manager.ev6_research.handoff import Handoff, MS


class TestHandoff(unittest.TestCase):
  def sequence(self, n=5, gap=100, left=False, echo=True):
    h = Handoff()
    for i in range(n):
      t = i * 50 * MS
      h.observe(t, 0, 0x1ba, bytes([0, 0, 0, 64 if left else 0, 0 if left else 1]) + bytes(19))
      h.sector(t, "R", [(300, 4, 1)] + [(8000, 13, 1)] * 6)
    for i in range(3):
      t = ((n-1)*50 + gap + i*30) * MS
      bits = (35 << 24) | (7 << 44) | (i*4 << 64) | (1978 << 78) | (2120 << 91)
      h.observe(t, 1, 0x180, bits.to_bytes(32, "little"))
    h.observe(t+30*MS, 128 if echo else 0, 0x1ea, ((1 << 96) | (6 << 75)).to_bytes(32, "little"))
    self.assertEqual(h.recent(t+2000*MS), [])
    return h.recent(t+50*MS)[0]

  def test_sequence(self):
    e = self.sequence()
    self.assertEqual((e["side"], e["prior_ms"], e["echo_ms"]), ("R", 160, 30))

  def test_missing_evidence(self):
    self.assertIsNone(self.sequence(n=4)["prior_ms"])
    self.assertIsNone(self.sequence(left=True)["prior_ms"])
    self.assertIsNone(self.sequence(gap=2100)["prior_ms"])
    self.assertIsNone(self.sequence(echo=False)["echo_ms"])

  def test_invalid_and_jumping(self):
    for raw in (8000, 610):
      h = Handoff()
      for i in range(10):
        t = 50 * i * MS
        h.bcw["L"] = t
        h.sector(t, "L", [(raw if i % 2 else 300, 4, 1)])
      self.assertFalse(h.last_run)
