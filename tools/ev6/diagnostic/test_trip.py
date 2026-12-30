import unittest
from types import SimpleNamespace as Obj

from trip import Trip


def message(kind, t, **fields):
  return Obj(which=lambda: kind, logMonoTime=int(t * 1e9), **{kind: Obj(**fields)})


class Drive:
  """100 samples a second, everything normal unless said otherwise."""
  def __init__(self):
    self.trip, self.t = Trip(), 1000.0

  def go(self, seconds, lat=True, enabled=True, alert="", status="normal", v=20.0, **car):
    state = {"vEgo": v, "aEgo": 0.0, "brakePressed": False, "gasPressed": False, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False,
             "steeringTorque": 0.0, "steeringAngleDeg": 0.0, "canValid": True, "steerFaultTemporary": False, "steerFaultPermanent": False,
             "stockAeb": False, "stockFcw": False} | car
    for _ in range(round(seconds * 100)):
      self.t += 0.01
      self.trip.feed(message("carControl", self.t, latActive=lat, longActive=enabled))
      self.trip.feed(message("carState", self.t, **state))
      self.trip.feed(message("selfdriveState", self.t, enabled=enabled, alertType=alert, alertStatus=status, alertText1="甲", alertText2=""))
    return self

  def lead(self, distance, closing):
    for _ in range(20):
      self.t += 0.05
      self.trip.feed(message("carState", self.t, **({"vEgo": 20.0} | self.quiet)))
      self.trip.feed(message("radarState", self.t, leadOne=Obj(present=True, dRel=distance, vRel=-closing)))
      distance -= closing * 0.05

  quiet = {"aEgo": 0.0, "brakePressed": False, "gasPressed": False, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False,
           "steeringTorque": 0.0, "steeringAngleDeg": 0.0, "canValid": True, "steerFaultTemporary": False, "steerFaultPermanent": False,
           "stockAeb": False, "stockFcw": False}

  def report(self):
    return self.trip.report()


class TestTrip(unittest.TestCase):
  def test_an_empty_drive(self):
    report = Trip().report()
    self.assertEqual((report["events"], report["timeline"], report["km"], report["lateral"]), ([], [], 0.0, None))

  def test_distance_and_shares(self):
    report = Drive().go(50).go(50, lat=False, enabled=False, brakePressed=True).report()
    self.assertAlmostEqual(report["km"], 2.0, places=1)
    self.assertAlmostEqual(report["lateral"], 50, delta=1)
    self.assertEqual([e["text"] for e in report["events"]], ["你踩煞車"])

  def test_a_gap_in_the_logs_is_not_driven(self):
    drive = Drive().go(10)
    drive.t += 600
    self.assertAlmostEqual(drive.go(10).report()["km"], 0.4, places=1)

  def test_corrections_to_one_side(self):
    drive = Drive()
    for _ in range(4):
      drive.go(5).go(1.5, steeringPressed=True, steeringTorque=300.0)
    drive.go(5).go(0.4, steeringPressed=True, steeringTorque=-300.0).go(1)  # too short
    drive.go(1, leftBlinker=True).go(2, steeringPressed=True, steeringTorque=300.0).go(1)  # a lane change
    report = drive.report()
    self.assertEqual((report["counts"]["往左"], report["counts"]["往右"]), (4, 0))
    self.assertTrue(any("偏右" in p["text"] for p in report["highlights"]))

  def test_the_hand_without_openpilot_is_no_correction(self):
    self.assertEqual(Drive().go(3, lat=False, steeringPressed=True, steeringTorque=300.0).go(1).report()["counts"]["修正"], 0)

  def test_who_brakes(self):
    report = Drive().go(2).go(1, aEgo=-3.5).go(2).go(1, aEgo=-4.0, brakePressed=True).go(1).report()
    self.assertEqual([e["text"][:5] for e in report["events"]], ["OP 煞車", "你踩的煞車"])

  def test_warnings_with_their_length(self):
    report = Drive().go(1).go(2, alert="fcw/warning", status="critical").go(1, alert="preLaneChangeLeft/warning").go(1).report()
    self.assertEqual([(e["kind"], e["level"]) for e in report["events"]], [("警告", 3)])
    self.assertIn("2.0 秒", report["events"][0]["text"])
    self.assertEqual(report["highlights"][0]["level"], 3)

  def test_the_system_gives_up(self):
    drive = Drive().go(1)
    drive.trip.feed(Obj(which=lambda: "onroadEvents", logMonoTime=int(drive.t * 1e9),
                        onroadEvents=[Obj(name="commIssue", userDisable=False, softDisable=True, immediateDisable=False)]))
    report = drive.go(1, enabled=False).report()
    self.assertEqual((report["events"][0]["kind"], report["events"][0]["level"]), ("退出", 3))
    self.assertIn("commIssue", report["events"][0]["text"])

  def test_closing_in_on_the_car_ahead(self):
    drive = Drive()
    drive.lead(20.0, 10.0)
    report = drive.report()
    self.assertEqual(report["counts"]["跟車"], 1)
    self.assertIn("最短 1.", report["events"][0]["text"])
    self.assertAlmostEqual(report["follow"]["least"], 0.5, delta=0.05)

  def test_steering_plots(self):
    import numpy as np
    drive = Drive().go(1)
    t = np.arange(1001.0, 1011.0, 0.04)
    rows = np.zeros((len(t), 10))
    rows[:, 0], rows[:, 1], rows[:, 2], rows[:, 3], rows[:, 5] = t, 10.0, 10 * (t - 1001), 10 * (t - 1001) + 5, 0.5
    rows[:, 6], rows[:, 7] = t < 1006, t > 1004
    drive.trip.plot(rows)
    plots = drive.report()["steering"]
    piece = plots["pieces"][0]
    self.assertEqual({len(piece[k]) for k in ("wheel", "model", "torque", "kmh", "who")}, {len(piece["wheel"])})
    self.assertAlmostEqual(len(piece["wheel"]) * plots["step"], 10.0, delta=0.2)
    self.assertEqual((piece["wheel"][20], piece["model"][20], piece["torque"][20], piece["kmh"][20]), (200, 250, 50, 36))
    self.assertEqual([piece["who"][i] for i in (10, 40, 80)], [1, 3, 2])

  def test_no_full_log_no_plots(self):
    self.assertEqual(Drive().go(1).report()["steering"]["pieces"], [])

  def test_frames_that_are_missing(self):
    trip = Trip()
    for i, frame in enumerate([1, 2, 3, 13, 14]):
      trip.feed(message("modelV2", 10 + 0.05 * i, frameId=frame, modelExecutionTime=0.04, big=True, laneLineProbs=[]))
    model = trip.report()["model"]
    self.assertEqual((model["lost"], model["frames"], model["big"]), (9, 5, 100.0))


if __name__ == "__main__":
  unittest.main()
