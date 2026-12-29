"""Offline tests for the turns of Google Maps on the phone. The wording is that of a recording, the names of the roads are made up."""
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import mock

from openpilot.cereal import log
from openpilot.selfdrive.car import nav_signal
from openpilot.selfdrive.navigation import google_guide, navd, route, route_signal
from tools.ev6.test_navigation import desire

SAYS = {
  "50 公尺 · 向左轉進入測試路二段/市7鄉道": (50, "turn", "left", "測試路二段/市7鄉道"),
  "1.2 公里 · 向右轉進入中正路": (1200, "turn", "right", "中正路"),
  "1,200 公尺 · 向右轉": (1200, "turn", "right", "向右轉"),
  "150 公尺 · 於測試街526巷處迴轉": (150, "turn", "uturn", None),
  "於測試路二段處迴轉": (None, "turn", "uturn", None),
  "朝測試路三段前進": (None, "continue", "straight", "測試路三段"),
  "80 公尺 · 向左急轉進入山路": (80, "turn", "sharp left", "山路"),
  "80 公尺 · 稍向右轉進入山路": (80, "turn", "slight right", "山路"),
  "300 公尺 · 靠左行駛": (300, "turn", "slight left", None),
  "300 公尺 · 向右轉走上匝道": (300, "off ramp", "slight right", None),
  "90 公尺 · 向左轉，然後向右轉": (90, "turn", "left", None),
  "90 公尺 · 向左轉進入左營路": (90, "turn", "left", "左營路"),
  "90 公尺 · 向右轉進入圓環街": (90, "turn", "right", "圓環街"),
  "200 公尺 · 於圓環走第 2 個出口": (200, "roundabout", "straight", None),
  "左營路": (None, "", "", "左營路"),
  "正在重新規劃路線…": (None, "", "", None),
  "參考 Google 地圖行駛": (None, "", "", None),
  "70 公尺 · 左轉或右轉": (70, "", "", None),
  "": (None, "", "", None),
}


class Drive:
  """The phone, the C4's server and navd on a straight road to a turn"""
  def __init__(self, folder, mode=2, chosen=None):
    self.file = Path(folder) / "guide.json"
    self.values = {google_guide.PARAM: mode, "NavDestination": chosen}
    self.now, self.v, self.id = 1000.0, 10.0, 0
    self.engine = navd.RouteEngine.__new__(navd.RouteEngine)
    self.engine.params = self.values
    self.engine.google = google_guide.GoogleGuide(self.file)
    self.engine.sm = {"carState": Obj(vEgo=0.0)}
    self.engine.step_idx = None

  def say(self, title, age=0.0, new=True):
    self.id += new
    google_guide.keep({"id": self.id, "title": title, "age": age}, self.now, self.file)

  def ask(self):
    self.engine.sm["carState"].vEgo = self.v
    instruction = Obj()
    with mock.patch.object(navd.time, "monotonic", return_value=self.now):
      valid = self.engine.google_instruction(instruction)
    if not valid:
      return None
    instruction.allManeuvers = [Obj(**m) for m in getattr(instruction, "allManeuvers", [])]
    return instruction

  def turn(self, instruction):
    sm = type("Sm", (dict,), {"seen": {"navInstruction": True}, "alive": {"navInstruction": True}, "valid": {"navInstruction": instruction is not None},
                              "logMonoTime": {"navInstruction": int(self.now * 1e9)}})(navInstruction=instruction, carState=Obj(vEgo=self.v))
    return route.next_turn(sm, self.now + 0.001)


class TestGoogleGuide(unittest.TestCase):
  def setUp(self):
    self.folder = self.enterContext(tempfile.TemporaryDirectory())

  def test_wording(self):
    for title, (distance, kind, modifier, road) in SAYS.items():
      said = google_guide.parse(title)
      self.assertEqual((said["distance"], said["type"], said["modifier"]), (distance, kind, modifier), title)
      if road is not None:
        self.assertEqual(said["road"], road, title)

  def test_a_drive_to_the_turn(self):
    """Rounded to 10 m, up to 1 s until navd looks: signal at about 100 m, slower in time, and never more than 8 m off"""
    for side, words in (("left", "向左轉"), ("right", "向右轉")):
      for start, delay in ((230.0, 0.0), (233.0, 0.5), (238.0, 0.9)):
        drive, wish = Drive(self.folder), nav_signal.TurnWish()
        real, said, lamp_at, speeds = start, None, None, []
        since = 0.0
        for step in range(400):
          drive.now += 0.1
          real -= drive.v * 0.1
          then = real + drive.v * delay  # where the car was when Google said it
          shown = round(then / 10) * 10
          if then < 15:
            title = f"{words}進入測試路"
          else:
            title = f"{shown} 公尺 · {words}進入測試路"
          if title != said:
            drive.say(title, delay)
            said, since = title, drive.now - delay
          elif step % 20 == 0:
            drive.say(title, drive.now - since, new=False)
          if step % 10 == 0:
            instruction = drive.ask()
            if real > -5:
              self.assertLess(abs(instruction.maneuverDistance - real), 8, (start, delay, real))
            turn = drive.turn(instruction)
            side_now = wish.update(turn, 0.0, drive.now)
            if side_now and lamp_at is None:
              lamp_at = real
              self.assertEqual(side_now, side)
            speeds.append((real, route.approach_speed(turn)))
            self.assertIsNone(route.requested_turn(turn, 5.0, False))  # it never steers
          if real < -8:
            break
        self.assertTrue(80 < lamp_at < 113, lamp_at)
        self.assertTrue(all(s is not None and s < 9 for r, s in speeds if 0 < r < 25), speeds)
        self.assertTrue(all(s > 15 for r, s in speeds if r > 200), speeds)

  def test_what_does_nothing(self):
    for mode, title in ((0, "50 公尺 · 向左轉"), (1, "50 公尺 · 向左轉"), (2, "向左轉"), (2, "50 公尺 · 看不懂的話"), (2, "50 公尺 · 於測試路處迴轉"),
                        (2, "50 公尺 · 靠左行駛"), (2, "正在重新規劃路線…"), (2, "")):
      drive = Drive(self.folder, mode)
      drive.say(title)
      turn = drive.turn(drive.ask())
      self.assertIsNone(nav_signal.TurnWish().update(turn, 0.0, drive.now), title)
      self.assertIsNone(route.approach_speed(turn), title)

  def test_what_does_not_turn(self):
    for mode, title in ((2, "20 公尺 · 向左轉"), (3, "向左轉"), (3, "20 公尺 · 看不懂的話"), (3, "20 公尺 · 於測試路處迴轉"), (3, "20 公尺 · 靠左行駛"),
                        (3, "20 公尺 · 向右轉走上匝道"), (3, "朝測試路前進"), (3, "正在重新規劃路線…")):
      drive = Drive(self.folder, mode)
      drive.say(title)
      self.assertIsNone(route.requested_turn(drive.turn(drive.ask()), 5.0, False), title)

  def corner(self, side, error, changes_at, mode=3, next_words="朝下一條路前進", turns=True, speed=5.0):
    """20 Hz through a corner at 5 m/s with the signal, the model's request and the desire as in the car. error: m that Google is off.
    changes_at: m past the corner where Google goes on to the next one. Returns [(m past the corner, desire, lamp)]"""
    drive, wish, dh = Drive(self.folder, mode), nav_signal.TurnWish(), desire.DesireHelper()
    self.enterContext(mock.patch.object(route_signal.messaging, "recv_one_or_none", return_value=None))
    self.enterContext(mock.patch.object(route_signal.messaging, "sub_sock", return_value=None))
    signal = route_signal.RouteSignal()
    drive.v, past, said, out, instruction = speed, -130.0, None, [], None
    names, since = {log.Desire.none: "none", log.Desire.turnLeft: "turnLeft", log.Desire.turnRight: "turnRight"}, 0.0
    words = "向左轉" if side == "left" else "向右轉"
    for step in range(1000):
      drive.now += 0.05
      past += drive.v * 0.05
      shown = round((error - past) / 10) * 10
      title = next_words if past > changes_at else f"{words}進入測試路" if shown < 20 else f"{shown} 公尺 · {words}進入測試路"
      if title != said or step % 40 == 0:
        since = drive.now if title != said else since
        drive.say(title, drive.now - since, new=title != said)
        said = title
      if step % 20 == 0:
        instruction, sent = drive.ask(), drive.now
      sm = type("Sm", (dict,), {"seen": {"navInstruction": True}, "alive": {"navInstruction": True}, "valid": {"navInstruction": instruction is not None},
                                "logMonoTime": {"navInstruction": int(sent * 1e9) - 1000}})(navInstruction=instruction, carState=Obj(vEgo=drive.v))
      turn = route.next_turn(sm, drive.now)
      angle = 200.0 if turns and -5 < past < 12 else 0.0
      lamp = wish.update(turn, angle, drive.now)
      signal.lit, signal.time = lamp or "", drive.now
      own = signal.update(turn, drive.v, drive.now)
      car = Obj(vEgo=drive.v, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False, steeringPressed=False, steeringTorque=0,
                brakePressed=False)
      dh.update(car, True, 0.0, False, False, route.requested_turn(turn, drive.v, False), own)
      out.append((past, names[dh.desire], lamp))
      if past > 60:
        return out

  def test_it_turns_and_finishes(self):
    for side, name in (("left", "turnLeft"), ("right", "turnRight")):
      for error in (-8, 0, 8):
        for changes_at in (2, 8, 14):
          for next_words in ("朝下一條路前進", "向右轉進入下一條路", "300 公尺 · 向右轉進入下一條路"):
            out = self.corner(side, error, changes_at, next_words=next_words)
            case = side, error, changes_at, next_words
            on = [past for past, wanted, _ in out if wanted == name]
            self.assertTrue(-45 < on[0] < -15, (case, on[0]))  # 30 m, the error and the rounding
            gaps = [past for past, wanted, _ in out if -10 < past < 10 and wanted != name]
            self.assertLessEqual(len(gaps), 3, (case, gaps))  # the helper itself leaves out a frame in 98
            self.assertLess(on[-1], 35, case)
            self.assertTrue(all(lamp == side for past, _, lamp in out if -80 < past < 10), case)
            self.assertFalse({wanted for _, wanted, _ in out} - {name, "none"}, case)

  def test_a_faster_car_is_told_earlier(self):
    for speed, low, high in ((5.0, -36, -24), (8.0, -46, -34), (9.7, -54, -39), (10.8, -56, -39)):  # 45 m at the most, and up to 1 s of rounding
      on = [past for past, wanted, _ in self.corner("right", 0, 8, speed=speed) if wanted == "turnRight"]
      self.assertTrue(low < on[0] < high, (speed, on[0]))
    self.assertEqual({wanted for _, wanted, _ in self.corner("right", 0, 8, speed=11.5)}, {"none"})

  def test_only_the_turn_mode_turns(self):
    self.assertEqual({wanted for _, wanted, _ in self.corner("left", 0, 8, mode=2)}, {"none"})

  def test_a_turn_that_was_missed(self):
    """Straight on, and Google says so late: nothing is asked for any more soon after the junction"""
    for changes_at in (15, 50):
      on = [past for past, wanted, _ in self.corner("left", 0, changes_at, turns=False) if wanted != "none"]
      self.assertLess(on[-1], 30, changes_at)

  def test_our_own_route_goes_before(self):
    drive = Drive(self.folder, 2, {"longitude": 0, "latitude": 0})
    drive.say("50 公尺 · 向左轉")
    self.assertIsNone(drive.ask())

  def test_the_phone_goes_away(self):
    drive = Drive(self.folder)
    self.assertIsNone(drive.ask())
    drive.say("50 公尺 · 向左轉")
    self.assertIsNotNone(drive.ask())
    drive.now += google_guide.SILENCE + 0.1
    self.assertIsNone(drive.ask())
    drive.file.write_text("{")
    self.assertIsNone(drive.ask())
    drive.file.write_text(json.dumps({"id": 1, "title": "50 公尺 · 向左轉", "since": 1e9, "time": 1e9}))  # from before a restart
    self.assertIsNone(drive.ask())

  def test_an_old_distance_does_not_count(self):
    drive = Drive(self.folder)
    drive.say("200 公尺 · 向左轉", age=20.0)
    turn = drive.turn(drive.ask())
    self.assertIsNone(nav_signal.TurnWish().update(turn, 0.0, drive.now))
    self.assertIsNone(route.approach_speed(turn))

  def test_standing_still(self):
    drive = Drive(self.folder)
    drive.v = 0.0
    drive.say("20 公尺 · 向左轉")
    for _ in range(60):
      self.assertEqual(drive.ask().maneuverDistance, 20)
      drive.now += 1.0
      drive.say("20 公尺 · 向左轉", age=5.0, new=False)

  def test_a_turn_that_google_never_ends(self):
    drive = Drive(self.folder)
    drive.say("20 公尺 · 向左轉")
    for _ in range(8):
      last = drive.ask()
      drive.now += 1.0
      drive.say("20 公尺 · 向左轉", new=False)
    self.assertIsNone(route.approach_speed(drive.turn(last)))
    self.assertIsNone(route.requested_turn(drive.turn(last), 5.0, False))


if __name__ == "__main__":
  unittest.main()
