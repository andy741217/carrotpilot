import importlib.util
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location("surround_objects", Path(__file__).resolve().parents[2] / "openpilot/selfdrive/car/surround_objects.py")
so = importlib.util.module_from_spec(spec)
spec.loader.exec_module(so)


def frame(x, y, vx, number, vy=0):
  value = number << 24
  for start, bits, v in ((64, 12, x), (76, 11, y), (87, 11, vx), (98, 10, vy)):
    value |= (round(v / so.SCALE) & ((1 << bits) - 1)) << start
  return value.to_bytes(24, "little")


EMPTY = (0x7FF << 64).to_bytes(24, "little")


class TestSurroundObjects(unittest.TestCase):
  def feed(self, s, t, *objects):
    s.observe([(int(t * 1e9), [(0x279 + i, data, 1) for i, data in enumerate(objects)])])
    return s.points(t)

  def test_decode(self):
    self.assertEqual([round(v, 1) for v in so.decode(frame(-12.3, 3.4, -5.6, 42, -1.7))], [-12.3, 3.4, -5.6, -1.7, 42])
    # a real frame of an oncoming car next to us, recorded 2026-12-23
    self.assertEqual([round(v, 1) for v in so.decode(bytes.fromhex("f45948a700590269f45f05d503f01f0013d0c292a20a0000"))], [-1.2, 8.5, -8.6, 0.0, 39])
    self.assertIsNone(so.decode(EMPTY))

  def test_position(self):
    (number, d, y, v), = self.feed(so.SurroundObjects(), 1.0, frame(-10, 3.2, 2, 5), frame(20, 0, 0, 6), frame(-80, 0, 0, 7), EMPTY)
    self.assertEqual((number, round(d, 2), round(y, 2), round(v, 2)), (so.FIRST_ID, round(-10 - so.HALF_LENGTH, 2), round(3.2 + so.LATERAL_OFFSET, 2), 2))

  def test_ids(self):
    s = so.SurroundObjects()
    # the same radar id twice in one cycle, then both move and swap slots
    a = {round(d): n for n, d, *_ in self.feed(s, 1.0, frame(-10, 3, 2, 5), frame(-30, -3, 0, 5))}
    b = {round(d): n for n, d, *_ in self.feed(s, 1.05, frame(-30, -3, 0, 5), frame(-9.9, 3, 2, 5))}
    self.assertEqual((a[-12], a[-32]), (b[-12], b[-32]))
    self.assertEqual(len(set(a.values())), 2)
    # reused for something elsewhere
    self.assertNotIn(self.feed(s, 1.1, frame(-20, 0, 0, 5), EMPTY)[0][0], a.values())

  def banks(self, s, t, first=(), second=()):
    s.observe([(int(t * 1e9), [(0x279 + i, first[i] if i < len(first) else EMPTY, 1) for i in range(3)] +
                              [(0x241 + i, second[i] if i < len(second) else EMPTY, 1) for i in range(3)])])
    return s.points(t)

  def test_both_banks(self):
    s = so.SurroundObjects(True)
    # one car in both banks and one that only the second bank has
    a = self.banks(s, 1.0, [frame(-10, 3, 2, 5)], [frame(-10.5, 3.3, 2, 9), frame(-30, -3, 1, 5, 0.8)])
    self.assertEqual([round(p[1] + so.HALF_LENGTH) for p in a], [-10, -30])
    # the car keeps its number when only the other bank still sees it, and when the first one is back
    b = self.banks(s, 1.05, [], [frame(-10.4, 3.3, 2, 9), frame(-30, -3, 1, 5, 0.8)])
    c = self.banks(s, 1.1, [frame(-9.8, 3, 2, 6)], [frame(-10.3, 3.3, 2, 9), frame(-29.9, -3, 1, 5, 0.8)])
    self.assertEqual({p[0] for p in a}, {p[0] for p in b})
    self.assertEqual({p[0] for p in a}, {p[0] for p in c})
    # the switch goes back to one bank
    self.assertEqual(len(self.banks(so.SurroundObjects(False), 1.0, [frame(-10, 3, 2, 5)], [frame(-30, -3, 1, 5)])), 1)

  def test_stale_and_other_traffic(self):
    s = so.SurroundObjects()
    self.feed(s, 1.0, frame(-10, 0, 0, 1))
    self.assertEqual(s.points(1.5), [])
    s.observe([(int(2e9), [(0x279, frame(-10, 0, 0, 1), 0), (0x279, b"short", 1), (0x300, frame(-10, 0, 0, 1), 1)])])
    self.assertEqual(s.points(2.0), [])


if __name__ == "__main__":
  unittest.main()
