"""The guide for a parking: a driver who does what the phone says, a car with a slow steering wheel, and sensors that are a little wrong"""
import json
import math
import os
import random
import re
import tempfile
import time
import unittest
from unittest import mock

from openpilot.system.mapweb import park_guide as module
from openpilot.system.mapweb.park_guide import ParkGuide, Space, curvature, move, plan, way_back, wheel
from openpilot.system.mapweb.spaces import Spaces


def drive_count(drive):
  """So that every result has a time of its own, the drive is faster than the clock"""
  drive.written += 1
  return drive.written


class Drive:
  hand = 1.0  # how much of what it is told the driver does
  written, state_file, since, bad, rolled = 0, None, None, 0.0, 0  # until `bad` the steering does not hold
  lets_go, held, jolts, result_file = 0.0, False, 0, None  # how often a second the steering lets go, and whether it holds the wheel

  def __init__(self, seed=None, side="left", speed=0.55):
    self.random = random.Random(seed)
    exact = seed is None
    self.exact, self.scale = exact, 1.0 if exact else self.random.gauss(1, 0.007)
    self.turned, self.bias = (1.0, 0.0) if exact else (self.random.gauss(1, 0.006), math.radians(self.random.gauss(0, 0.02)))
    self.guide, self.here, self.now, self.real = ParkGuide(), Spaces(), 100.0, (0.0, 0.0, 0.0)
    self.gear, self.wheel, self.speed, self.wanted, self.usual, self.react = "D", 0.0, 0.0, None, speed, 0.0
    self.refused = None
    self.side, self.sign, self.least, self.says, self.free = side, 1 if side == "left" else -1, 9.0, [], True
    self.space = Space(-self.guide.BACK_OF_US, self.guide.FACE, self.guide.WIDTH)
    with mock.patch.object(module.time, "monotonic", lambda: self.now):
      self.guide.press({"side": side})

  def step(self):
    self.now += 0.05
    step = self.speed * 0.05 * (-1 if self.gear == "R" else 1)
    before, self.real = self.real, move(self.real, self.wheel, step)
    self.here.move(self.now, step / 0.05 * self.scale, self.wheel, (self.real[2] - before[2]) / 0.05 * self.turned + self.bias)
    self.guide.heard = self.now
    shown, order = self.guide.update(self.now, self.here, self.gear, self.wheel, self.speed, self.free)
    if shown is None:
      return None
    say = shown["say"]
    if not self.says or self.says[-1].split(" ")[0] != say.split(" ")[0]:
      self.says.append(say)
    if order is not None and order["steer"] and order["session"] != self.refused:
      if not self.held and abs(self.wheel) > 15.0:  # it would kick
        self.jolts += 1
      self.held, self.wanted = True, order["angle"]
      if self.state_file:
        self.since = self.since if self.since is not None and self.now > self.bad else self.now
        steady = self.now - self.since > 1.5
        with open(self.state_file, "w") as f:
          json.dump({"session": order["session"], "steady": steady}, f)
        if not steady:
          self.wanted = self.wheel
          if self.speed > 0.0:
            self.rolled += 1
      self.wheel += min(max(self.wanted - self.wheel, -4.5), 4.5)
      if self.lets_go and abs(self.wheel) > 15.0 and self.random.random() < self.lets_go * 0.05:
        self.held, self.refused = False, order["session"]
        with open(self.result_file, "w") as f:
          json.dump({"why": "方向機放掉了", "loose": True, "mode": "park"}, f)
        os.utime(self.result_file, (time.time() + 0.01 * drive_count(self),) * 2)
    else:
      self.held, self.since = False, None
    if self.guide.by_hand and (told := re.search(r"方向盤往(左|右) (\d+) 度", shown["hint"])):  # as a person: not at once, and not exactly
      way = float(told[2]) * (1 if told[1] == "左" else -1) * self.hand
      self.wheel += min(max(way, -6.0), 6.0) if abs(way) > 6.0 else 0.0
    x, y, h = self.real
    self.least = min(self.least, self.space.room([(x, self.sign * y, self.sign * h)]))
    go = say.startswith("慢慢")
    if go:
      target = self.usual if self.exact else self.usual + self.random.uniform(-0.2, 0.25)
      self.speed += min(max(target - self.speed, -0.04), 0.03)
      self.react = 0.0 if self.exact else self.random.uniform(0.1, 0.5)
    else:
      self.react -= 0.05
      if self.react <= 0:
        self.speed = max(0.0, self.speed - 0.1)
    if self.speed == 0 and "掛" in say and "P" not in say:
      self.gear = say[-1]
    return shown

  def run(self, seconds=240):
    for _ in range(round(seconds * 20)):
      shown = self.step()
      if shown is None or shown["stage"] in ("done", "end"):
        break
    return shown

  def off(self):
    x, _, h = self.real
    return x - self.space.middle, math.degrees(self.sign * h) + 90


@mock.patch.object(ParkGuide, "STATE", "/nonexistent")
@mock.patch.object(ParkGuide, "RESULT", "/nonexistent")
class TestParkGuide(unittest.TestCase):
  def test_the_bend_of_the_steering_wheel(self):
    self.assertAlmostEqual(curvature(441), 0.181, delta=0.003)  # measured
    for angle in (-430, -100, 0, 30, 430):
      self.assertAlmostEqual(wheel(curvature(angle)), angle, places=3)

  def test_parks_on_both_sides(self):
    for side in ("left", "right"):
      drive = Drive(side=side)
      shown = drive.run()
      self.assertEqual(shown["stage"], "done", drive.says)
      off, turned = drive.off()
      self.assertLess(abs(off), 0.05)
      self.assertLess(abs(turned), 1.5)
      self.assertGreater(drive.least, 0.1)
      self.assertEqual([s.split(" ")[0] for s in drive.says if "慢慢" in s or "掛" in s], ["慢慢往前", "踩住煞車，掛", "慢慢倒車", "停好了，掛"], drive.says)

  def test_a_driver_and_sensors_that_are_not_exact(self):
    offs = []
    for seed in range(24):
      drive = Drive(seed, ("left", "right")[seed % 2])
      shown = drive.run()
      self.assertEqual(shown["stage"], "done", (seed, drive.says, shown["hint"]))
      offs.append(abs(drive.off()[0]))
    self.assertLess(sorted(offs)[len(offs) * 8 // 10], 0.25, sorted(offs))
    self.assertLess(max(offs), 0.6)

  def test_what_ends_it(self):
    for name, change, why in (("phone", lambda d: setattr(d, "quiet", True), "手機"), ("engaged", lambda d: setattr(d, "free", False), "OP"),
                              ("can", lambda d: setattr(d.here, "move", lambda *a: None) or setattr(d.here, "t", d.now - 1.0), "車速"),
                              ("button", lambda d: d.guide.press({"side": ""}), "停止"),
                              ("card", lambda d: setattr(d.guide, "let_go", lambda: "方向盤有人在抓"), "有人在抓")):
      drive = Drive()
      for _ in range(100):
        drive.step()
      change(drive)
      if name == "phone":
        drive.now += 5.0
        drive.here.move(drive.now, 0.0, 0.0)
        shown, order = drive.guide.update(drive.now, drive.here, drive.gear, drive.wheel, 0.0, True)
      elif name == "can":
        for _ in range(60):  # it waits for a moment, and says stop
          shown = drive.step()
        _, order = drive.guide.update(drive.now, drive.here, drive.gear, drive.wheel, 0.0, drive.free)
      else:
        shown = drive.step()
        _, order = drive.guide.update(drive.now, drive.here, drive.gear, drive.wheel, 0.0, drive.free)
      self.assertEqual(shown["stage"], "end", name)
      self.assertIn(why, shown["hint"])
      self.assertFalse(order["steer"])  # once more, so that the wheel is let go at once

  def test_does_not_start_while_rolling_or_engaged(self):
    for speed, free in ((1.0, True), (0.0, False)):
      drive = Drive()
      drive.speed, drive.free = speed, free
      self.assertEqual(drive.step()["stage"], "end")

  def test_only_holds_while_the_gear_is_wrong(self):
    """It keeps the angle that it has, nothing new: after letting go it could not take hold of a turned wheel again"""
    drive, angle, changes = Drive(), None, 0
    for _ in range(3000):
      shown, order = drive.guide.update(drive.now, drive.here, drive.gear, drive.wheel, drive.speed, True)
      if "掛" in shown["say"] and order and order["steer"]:
        self.assertEqual(order["angle"], angle)
        changes += 1
      angle = order["angle"] if order and order["steer"] else None
      if drive.step()["stage"] == "done":
        break
    self.assertEqual(drive.guide.stage, "done")
    self.assertGreater(changes, 0)

  def test_the_driver_goes_on_after_the_steering_let_go(self):
    """One way from there: no order to drive ahead because of it, none to straighten the wheel, and the steering takes nothing back"""
    offs, loose = [], 0
    with tempfile.TemporaryDirectory() as root, mock.patch.object(ParkGuide, "RESULT", os.path.join(root, "result")):
      for seed in range(40):
        drive = Drive(seed, side=("left", "right")[seed % 2])
        drive.lets_go, drive.result_file, drive.hand = 1 / 12, ParkGuide.RESULT, drive.random.uniform(0.85, 1.1)
        orders = []
        while (shown := drive.step())["stage"] not in ("done", "end") and drive.now < 700:
          if drive.guide.by_hand:
            orders.append((drive.held, shown["stage"], shown["say"]))
        self.assertEqual(shown["stage"], "done", (seed, drive.says, shown["hint"]))
        self.assertFalse(any(held for held, _, _ in orders[1:]))
        self.assertFalse(any("轉正" in say or "回正" in say for _, _, say in orders))
        if orders:
          loose += 1
          offs.append(abs(drive.off()[0]))
    self.assertGreater(loose, 20)
    self.assertLess(sorted(offs)[len(offs) * 8 // 10], 0.3, sorted(offs))

  def test_by_hand_says_which_way(self):
    for side in (1, -1):
      guide = ParkGuide()
      guide.side, guide.by_hand = side, True
      left, right = ("左", "右") if side > 0 else ("右", "左")
      self.assertEqual(guide.hand("慢慢倒車", "看後面，還有 2.0 m", 100.0, 60.0, False), ("慢慢倒車", f"方向盤往{left} 40 度，看後面，還有 2.0 m"))
      self.assertEqual(guide.hand("慢慢倒車", "", -100.0, 60.0, True), ("你來轉方向盤", f"煞車踩住，方向盤往{right} 160 度"))
      self.assertEqual(guide.hand("慢慢倒車", "", -100.0, 60.0, False), ("停，踩煞車", f"方向盤往{right} 160 度"))
      self.assertEqual(guide.hand("慢慢倒車", "", 65.0, 60.0, False), ("慢慢倒車", "方向盤保持這樣"))
      self.assertEqual(guide.hand("停，踩煞車", "", 0.0, 300.0, False), ("停，踩煞車", ""))

  def test_waits_for_the_speed(self):
    for seconds, still, stage, lost in ((2.0, True, "kept", 0), (30.0, True, None, 0), (2.0, False, None, 1)):
      here, guide = Spaces(), ParkGuide()
      now = 100.0
      def go(speed, heard=True):
        nonlocal now
        now += 0.05
        if heard:
          here.move(now, speed, 0.0)  # noqa: B023
        return guide.update(now, here, "D", 0.0, speed, True)[0]  # noqa: B023
      guide.press({"side": "keep"})
      self.assertEqual(go(0.0, False)["say"], "等一下")  # just started
      self.assertEqual(go(0.0)["say"], "方框記住了")
      for _ in range(10):
        go(0.5)
      if still:
        go(0.0)
      said = {go(0.0 if still else 0.5, False)["say"] for _ in range(round(min(seconds, 9.0) / 0.05))}
      self.assertIn("等一下", said)
      if seconds > 9:
        for _ in range(60):
          last = go(0.0, False)
        self.assertEqual(last["hint"], "收不到車速")
        continue
      last = go(0.0 if still else 0.5)
      self.assertEqual((here.lost, last["stage"] if stage else None), (lost, stage))
      if not stage:
        self.assertIn("漏了車速", last["hint"])


  def test_waits_for_the_speed_on_the_way(self):
    drive = Drive()
    while drive.guide.stage != "back" or drive.speed < 0.3:
      drive.step()
    for _ in range(20):
      drive.now += 0.05
      drive.guide.heard = drive.now
      shown, order = drive.guide.update(drive.now, drive.here, "R", drive.wheel, drive.speed, True)
    self.assertEqual(shown["say"], "停，踩煞車")
    self.assertTrue(order["steer"])
    for _ in range(60):
      drive.now += 0.05
      drive.guide.heard = drive.now
      shown, order = drive.guide.update(drive.now, drive.here, "R", drive.wheel, drive.speed, True)
    self.assertEqual((shown["stage"], shown["hint"]), ("end", "收不到車速"))


  def test_waits_until_the_steering_holds(self):
    with tempfile.TemporaryDirectory() as root, mock.patch.object(ParkGuide, "STATE", os.path.join(root, "state")):
      for side in ("left", "right"):
        drive = Drive(side=side)
        drive.state_file, drive.bad = ParkGuide.STATE, 125.0
        shown = drive.run()
        self.assertEqual(shown["stage"], "done", drive.says)
        self.assertEqual(drive.rolled, 0)  # it waits with the brake
        self.assertIn("踩住煞車", drive.says)
        self.assertLess(abs(drive.off()[0]), 0.2)

  def test_the_log_says_why_it_stopped(self):
    drive, lines = Drive(), []
    drive.guide.log = lines.append
    while drive.guide.stage != "back" or drive.speed < 0.3:
      drive.step()
    self.assertLess(len(lines), 12)  # only what is new
    for _ in range(80):
      drive.now += 0.05
      drive.here.move(drive.now, 0.0, drive.wheel)
      drive.guide.update(drive.now, drive.here, "R", drive.wheel, 0.0, True)  # the phone went dark
    self.assertIn("end 踩煞車 / 手機沒有回應 (R", lines[-1])

  def test_holds_the_wheel_while_the_gear_changes(self):
    drive = Drive()
    shown = drive.run()
    self.assertEqual((shown["stage"], drive.jolts), ("done", 0), drive.says)

  def test_the_wheel_has_to_be_straight_first(self):
    guide = ParkGuide()
    guide.kept, guide.stage = (0.0, 0.0, 0.0, 0.0, 0), "kept"
    for angle, straight in ((334.0, False), (-120.0, False), (10.0, True)):
      guide.ready, guide.checked, guide.now = True, math.inf, 100.0
      here = type("Here", (), {"x": 4.0, "y": 0.0, "heading": 0.0, "way": 4.0, "t": 100.0, "lost": 0})()
      guide.face_it, guide.pose = lambda here: None, lambda here: (4.0, 0.0, 0.0)
      guide.space = type("S", (), {"face": 5.0})()
      guide.show = lambda say, hint, pose: {"say": say}
      shown, _ = guide.wait(here, "D", True, angle)
      self.assertEqual(guide.ready, straight)
      self.assertEqual(shown["say"] == "方向盤先回正", not straight)

  def drive_out(self, drive, side, full=400.0, straight=3.5):
    """Out of the space and along the lane, as a driver does without us. Then to where the phone says"""
    drive.guide.asked = None
    drive.gear, place, sign = "D", drive.real, 1 if side == "left" else -1
    def go(way, angle, speed=1.0):
      for _ in range(round(way / abs(speed) / 0.05) if speed else 30):
        drive.now += 0.05
        before = drive.real
        drive.wheel += min(max(angle - drive.wheel, -15), 15)
        drive.real = move(drive.real, drive.wheel, speed * 0.05)
        drive.here.move(drive.now, speed, drive.wheel, (drive.real[2] - before[2]) / 0.05)
        shown, order = drive.guide.update(drive.now, drive.here, drive.gear, drive.wheel, abs(speed), True)
        self.assertFalse(order and order["steer"])
      return shown
    go(0, 0.0, 0.0)
    with mock.patch.object(module.time, "monotonic", lambda: drive.now):
      drive.guide.press({"side": "keep"})
    self.assertEqual(go(0, 0.0, 0.0)["say"], "方框記住了")
    go(straight, 0.0)
    while (left := math.pi / 2 - sign * (drive.real[2] - place[2])) > 0.03:
      go(0.05, sign * min(full, max(60.0, left * 600)))
    go(0.5, 0.0)
    for _ in range(4):
      shown = go(0, 0.0, 0.0)
      if shown["ready"] or "約" not in shown["hint"]:
        break
      go(float(shown["hint"].split("約 ")[1].split()[0]), 0.0, 1.0 if "往前" in shown["hint"] else -1.0)
    return place, shown, go

  def test_back_into_the_place_where_it_stood(self):
    for side in ("left", "right"):
      for full, straight in ((420.0, 3.0), (300.0, 4.5)):
        drive = Drive(side=side)
        place, shown, _ = self.drive_out(drive, side, full, straight)
        self.assertTrue(shown["ready"], shown)
        with mock.patch.object(module.time, "monotonic", lambda: drive.now):  # noqa: B023
          drive.guide.press({"side": "again"})
        drive.says, drive.space = [], Space(0, 0, 99)
        shown = drive.run()
        self.assertEqual(shown["stage"], "done", drive.says)
        x, y, h = (a - b for a, b in zip(drive.real, place, strict=True))
        self.assertLess(math.hypot(x, y), 0.2)
        self.assertLess(abs(math.degrees(h)), 2)
        self.assertIn("跟你剛才停的比", shown["hint"])
        drive.guide.press({"side": ""})
        self.assertEqual(drive.step()["stage"], "kept")  # the box stays for another try
        drive.guide.press({"side": ""})
        self.assertIsNone(drive.step())

  def test_box_is_forgotten_after_a_long_way(self):
    drive = Drive()
    _, _, go = self.drive_out(drive, "left")
    self.assertEqual(go(60.0, 0.0, 2.0)["stage"], "end")
    drive.guide.press({"side": ""})
    self.assertIsNone(go(0, 0.0, 0.0))

  def test_plan_keeps_away_from_everything(self):
    for face, width in ((3.8, 2.7), (4.0, 2.7), (4.5, 2.8)):
      space = Space(-1.0, face, width)
      room, angle, ahead = plan((0.0, 0.0, 0.0), space)
      poses = [(0.0, 0.0, 0.0)]
      for _ in range(round(ahead / 0.1)):
        poses.append(move(poses[-1], angle, 0.1))
      self.assertGreater(space.room(poses + way_back(poses[-1], space)), 0.1)
      self.assertGreaterEqual(room, 0.12)
    self.assertIsNone(plan((0.0, 0.0, 0.0), Space(-1.0, 2.6, 2.5)))  # as close as his first parking: not in one go
    started = time.monotonic()
    plan((0.0, 0.0, 0.0), Space(-1.0, 4.0, 2.7))
    self.assertLess(time.monotonic() - started, 1.0)


if __name__ == "__main__":
  unittest.main()
