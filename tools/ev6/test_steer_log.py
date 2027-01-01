"""The report on why the steering let go, out of a made-up log"""
import io
import os
import tempfile
import unittest
import zipfile

import zstandard

from openpilot.cereal import log
from tools.ev6 import steer_log


def answer(state, torque):
  d = bytearray(24)
  d[5], d[10:12] = state << 1, (torque + 4095).to_bytes(2, "little")
  return 0xEA, bytes(d), 0


def spas(state, angle, src):
  d = bytearray(24)
  d[11], d[12:14] = state << 2, round(angle * 10).to_bytes(2, "little", signed=True)
  return 0x165, bytes(d), src


def made(drop, hole=(9, 9), spike=(9, 9)):
  """1 s: agreed from 0.1 s on, let go at `drop`, none of ours while `hole`, a torque of 2001 while `spike`"""
  out = []

  def add(t, name, value):
    event = log.Event.new_message(logMonoTime=int((100 + t) * 1e9))
    if name in ("can", "sendcan"):
      frames = event.init(name, len(value))
      for frame, (address, data, src) in zip(frames, value, strict=True):
        frame.address, frame.dat, frame.src = address, data, src
    elif name == "carState":
      event.init("carState").gearShifter = "reverse"
    else:
      event.logMessage = value
    out.append(event.to_bytes())

  for i in range(100):
    t = i / 100
    frames = [answer(2 if 0.1 <= t < drop else 0, 2001 if spike[0] <= t < spike[1] else 32),
              (0x125, bytes([0, 0, 0, 5, 0]) + bytes(11), 0)]
    if i % 2 == 0:
      frames.append(spas(3, 0, 0))
      if t < drop and not hole[0] <= t < hole[1]:
        frames.append(spas(4 if t < 0.1 else 5, 0.3, 128))
    add(t, "can", frames)
    add(t, "carState", None)
    if t < drop:
      add(t, "sendcan", [spas(4 if t < 0.1 else 5, 0.3, 0)])
  add(1.0, "logMessage", '{"msg": "steer test: {\'why\': \'x\', \'phase\': \'steer\'}"}')
  return b"".join(out)


class TestSteerLog(unittest.TestCase):
  def lines(self, data):
    with tempfile.TemporaryDirectory() as root:
      path = os.path.join(root, "rlog.zst")
      with open(path, "wb") as f:
        f.write(zstandard.compress(data))
      got = steer_log.raw(path)
    seen = steer_log.read(got)
    self.assertEqual(len(seen["end"]), 1)
    return "\n".join(steer_log.report(seen, seen["end"][0][0]))

  def test_it_lets_go_by_itself(self):
    text = self.lines(made(0.3))
    self.assertIn("held 200ms answer 2>0 gear reverse", text)
    self.assertIn("gap 20 ", text)
    self.assertIn("let go 1x, torque over 600: never", text)

  def test_frames_are_missing(self):
    self.assertIn("gap 80 ", self.lines(made(0.3, hole=(0.2, 0.26))))

  def test_a_spike(self):
    self.assertIn("+0.20s 30ms 2001", self.lines(made(0.3, spike=(0.2, 0.23))))

  def test_a_log_that_is_cut_off(self):
    with tempfile.TemporaryDirectory() as root:
      path = os.path.join(root, "rlog.zst")
      packed = zstandard.compress(made(0.3) * 50)
      with open(path, "wb") as f:
        f.write(packed[:len(packed) * 2 // 3])
      steer_log.read(steer_log.raw(path))

  def test_the_file_for_the_phone(self):
    with tempfile.TemporaryDirectory() as root:
      paths = []
      for name, data in (("a", made(0.3)), ("b", b"")):
        paths.append(os.path.join(root, name))
        with open(paths[-1], "wb") as f:
          f.write(zstandard.compress(data))
      content, runs = steer_log.pack(paths)
    self.assertEqual(runs, 1)
    with zipfile.ZipFile(io.BytesIO(content)) as z:
      self.assertEqual(z.namelist(), ["00.txt"])
      lines = z.read("00.txt").decode().splitlines()
    for kind in (" c 0 ea ", " c 0 125 ", " c 0 165 ", " c 128 165 ", " s 0 165 ", " car reverse ", " end "):
      self.assertTrue(any(kind in line for line in lines), kind)


if __name__ == "__main__":
  unittest.main()
