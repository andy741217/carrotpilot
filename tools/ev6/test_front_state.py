import importlib.util
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location("front_state", Path(__file__).resolve().parents[2] / "openpilot/selfdrive/car/front_state.py")
fs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fs)


def frame(first, second=(0, 0)):
  return sum((state << 52 | count << 48) << 128 * k for k, (state, count) in enumerate((first, second))).to_bytes(32, "little")


class TestFrontState(unittest.TestCase):
  def feed(self, f, t, data, address=0x212, bus=1):
    f.observe([(int(t * 1e9), [(address, data, bus)])])

  def test_slots(self):
    f = fs.FrontState()
    self.feed(f, 1.0, frame((3, 0), (4, 7)))
    self.assertEqual((f.get(34, 1.0), fs.guesses(f.get(34, 1.0))), (3, 0))
    self.assertEqual((f.get(50, 1.0) & 7, fs.guesses(f.get(50, 1.0))), (4, 7))
    self.assertEqual((f.get(35, 1.0), f.get(34, 1.5)), (0, 0))  # never seen, too old

  def test_other_target(self):
    f = fs.FrontState()
    for t, state in ((1.0, 3), (1.05, 4), (1.1, 3)):
      self.feed(f, t, frame((state, 0)))
      self.assertEqual(fs.turn(f.get(34, t)), 0)
    for t, state in ((1.15, 0), (1.2, 1), (1.25, 2), (1.3, 3)):
      self.feed(f, t, frame((state, 0)))
      self.assertEqual(fs.turn(f.get(34, t)), 1)

  def test_other_traffic(self):
    f = fs.FrontState()
    self.feed(f, 1.0, frame((3, 0)), bus=0)
    self.feed(f, 1.0, b"short")
    self.assertEqual(f.slots, {})


if __name__ == "__main__":
  unittest.main()
