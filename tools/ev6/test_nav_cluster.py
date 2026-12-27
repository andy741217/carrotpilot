"""The route on the instrument cluster (selfdrive/car/nav_cluster.py)"""
import re
import unittest
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace as Obj

from opendbc.car import structs
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.car import nav_cluster
from openpilot.selfdrive.car.nav_cluster import BAR, CLEAR, DESTINATION, TURN, NavCluster, bar_frame, destination_frame, turn_frame

Gear = structs.CarState.GearShifter


class Sm(dict):
  def __init__(self, **nav):
    super().__init__(navInstruction=Obj(**nav))
    self.seen = self.alive = self.valid = {"navInstruction": True}
    self.logMonoTime = {"navInstruction": 0}


def route(kind="turn", modifier="right", meters=100., left=8300., seconds=900.):
  return Sm(maneuverType=kind, maneuverModifier=modifier, maneuverDistance=meters, distanceRemaining=left, timeRemaining=seconds)


def car(gear=Gear.drive, speed=0.):
  return Obj(gearShifter=gear, standstill=speed == 0., vEgo=speed)


def cluster(fingerprint=CAR.KIA_EV6, on=True):
  c = NavCluster(Obj(carFingerprint=fingerprint, passive=False, safetyConfigs=[Obj(safetyParam=32768)]))
  c.enabled = on
  return c


def run(c, seconds, sm, CS, start=100.):
  sent = []
  for k in range(round(seconds * 100)):
    now = start + k / 100
    if sm is not None:
      sm.logMonoTime["navInstruction"] = now * 1e9
    step = c.update(CS, sm if sm is not None else route(), now)
    assert len(step) <= 1
    sent += [(now, m) for m in step]
  return sent


class TestFrames(unittest.TestCase):
  def test_turns(self):
    # near right in 100 m, as ndg's translation of the head unit's message
    for args, data in ((("turn", "right", 100, True), "0d00000c64000000"), (("turn", "right", 600, False), "430000ff5802f000"),
                       (("turn", "left", 1500, False), "460000ff0100f150"), (("turn", "left", 1700, False), "460000ff0100f170"),
                       (("continue", "uturn", 90, True), "1f0000245a000000"), (("fork", "slight left", 200, True), "19000024c8000000")):
      self.assertEqual(turn_frame(*args), (TURN, bytes.fromhex(data), 0))

  def test_no_wrong_arrow(self):
    for kind, modifier in (("roundabout", "right"), ("arrive", "left"), ("turn", ""), ("turn", "sideways"), ("depart", "straight")):
      self.assertIsNone(turn_frame(kind, modifier, 100, True))

  def test_destination(self):
    self.assertEqual(destination_frame(8300, datetime(2026, 1, 1, 18, 46), 0xFF).dat.hex(), "31122eff08006000")
    self.assertEqual(destination_frame(1e9, datetime(2026, 1, 1), 0).dat[4:6], (999).to_bytes(2, "little"))

  def test_bar(self):
    self.assertEqual(bar_frame(100, True).dat.hex(), "ffffff00ffffff14")
    self.assertEqual(bar_frame(100, False).dat.hex(), "ffffff00ffffff00")

  def test_the_panda_lets_them_through(self):
    rules = (Path(__file__).parents[2] / "opendbc_repo/opendbc/safety/modes/hyundai_canfd.h").read_text()
    kick = rules.split("hda2_camera_scc_kick_tx_msgs[] = {")[1].split("};")[0]
    allowed = {(int(a, 16), int(b), int(n)) for a, b, n in re.findall(r"\{(0x\w+),\s*(\d),\s*(\d+),", kick)}
    for m in CLEAR:
      self.assertIn((m.address, m.src, len(m.dat)), allowed)


class TestCluster(unittest.TestCase):
  def test_route(self):
    sent = run(cluster(), 10, route(), car())
    self.assertEqual([m.address for _, m in sent[:3]], [TURN, BAR, DESTINATION])
    self.assertEqual(len(sent), 60)  # each twice a second

  def test_off(self):
    self.assertEqual(run(cluster(on=False), 5, route(), car()), [])
    self.assertEqual(run(cluster(CAR.HYUNDAI_IONIQ_5), 5, route(), car()), [])

  def test_arrow_goes_away(self):
    c = cluster()
    run(c, 1, route(), car())
    gone = route()
    gone.valid = {"navInstruction": False}
    sent = [m for _, m in run(c, 5, gone, car(), start=101.)]
    self.assertEqual(sent, list(CLEAR) * nav_cluster.CLEARS)

  def test_old_message(self):
    c, sm = cluster(), route()
    sm.logMonoTime["navInstruction"] = int(90e9)
    self.assertEqual([m for k in range(100) for m in c.update(car(), sm, 100 + k / 100)], [])

  def test_distance_goes_on_between_messages(self):
    c, sm = cluster(), route(meters=100.)
    sm.logMonoTime["navInstruction"] = int(99e9)
    self.assertEqual(c.update(car(speed=10.), sm, 100.)[0].dat[4], 90)

  def test_near_and_far_do_not_flicker(self):
    c, codes = cluster(), []
    for k, meters in enumerate((460, 420, 390, 420, 440, 460)):
      sent = run(c, .5, route(meters=meters), car(), start=100 + k / 2)
      codes.append(next(m.dat[0] for _, m in sent if m.address == TURN))
    self.assertEqual(codes, [0x43, 0x43, 0x0D, 0x0D, 0x0D, 0x43])

  def test_test_only_in_park(self):
    c = cluster(on=False)
    c.test = True
    self.assertEqual(run(c, 3, None, car(Gear.drive)), [])
    self.assertIn("P 檔", c.status)
    c.test = True
    sent = run(c, 25, None, car(Gear.park))
    self.assertEqual(list(dict.fromkeys(m.dat[0] for _, m in sent if m.address == TURN)), [0x0D, 0x43, 0x08])
    self.assertEqual([m for _, m in sent[-9:]], list(CLEAR) * 3)
    self.assertTrue(c.status.startswith("測試結束"))

  def test_test_ends_when_driving_off(self):
    c = cluster(on=False)
    c.test = True
    run(c, 2, None, car(Gear.park))
    sent = [m for _, m in run(c, 4, None, car(Gear.drive), start=102.)]
    self.assertEqual(sent[-9:], list(CLEAR) * 3)
    self.assertTrue(all(m in CLEAR for m in sent[3:]))

  def test_quiet_when_the_car_sends_them(self):
    c = cluster()
    c.observe([(0, [(TURN, b"", 128), (0x35, b"", 0)])])  # our own
    self.assertTrue(run(c, 1, route(), car()))
    c.observe([(0, [(TURN, bytes(8), 0)])])
    self.assertEqual(run(c, 5, route(), car(), start=101.), [])
    self.assertIn("0x4cc", c.status)

  def test_an_error_does_not_stop_card(self):
    c = cluster()
    self.assertEqual(c.update(car(), None, 100.), [])
    self.assertFalse(c.supported)
    self.assertEqual(c.update(car(), route(), 101.), [])


if __name__ == "__main__":
  unittest.main()
