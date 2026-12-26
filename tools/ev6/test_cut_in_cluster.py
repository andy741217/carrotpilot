"""A car that cuts in must stay on the instrument cluster all the way from beside us to ahead of us. Runs the real code of the cluster messages."""
import unittest
from types import SimpleNamespace as Obj

from opendbc.car.hyundai.hyundaicanfd import fill_ev6_cluster_corner_targets
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController
from openpilot.selfdrive.car.radar_points import CutInHold
from openpilot.system.manager.ev6_research.radar_interface import CornerClusterSmoother


def radar(d, y, v=0.0, vy=0.0, number=2105, source="corner430"):
  return Obj(radarSource=source, trackId=number, dRel=d, yRel=y, vRel=v, yvRel=vy, measured=True)


class Cluster:
  """card and carcontroller at 100 Hz, the radar at 20 Hz"""
  def __init__(self, hold=True):
    self.smoother, self.hold, self.lock = CornerClusterSmoother(), CutInHold() if hold else None, {}
    self.leads = LeadDataCarController(Obj(flags=0))
    self.raw, self.frame, self.rows = (), 0, []

  def step(self, raw, lead):
    now = 100 + self.frame / 100
    if self.frame % 5 == 0:
      self.raw = tuple(raw)
      self.smoother.update(tuple(p for p in raw if p.radarSource != "frontRadar"), now)
    points = tuple(self.smoother.output(now))
    if self.hold is not None:
      points = self.hold.update(points, self.raw, lead, now)
    one = Obj(status=lead is not None, dRel=lead or 0.0, vRel=0.0)
    self.leads.update_lead_data(Obj(leadOne=one, leadTwo=one))
    values = {f"{slot}_DETECT": 0 for slot in ("LF", "RF", "LR", "RR")}
    fill_ev6_cluster_corner_targets(values, points, self.lock, now)
    self.rows.append((self.frame / 100, values["LF_DETECT"], values["RF_DETECT"], self.leads.cluster_lead is not None, values.get("LF_DETECT_DISTANCE")))
    self.frame += 1


def cut_in(cluster, lead_from=0.7, seconds=8.0, d=18.0, speed=1.0):
  """From 3.4 m at the left to our middle. It becomes the lead when it is `lead_from` m from it, None: never"""
  for i in range(int(seconds * 100)):
    y = max(3.4 - max(i / 100 - 2, 0) * speed, 0.0)
    cluster.step([radar(d, y, vy=-speed if 0 < y < 3.4 else 0.0) if y > 1.2 else radar(d, y, number=7, source="frontRadar")],
                 d if lead_from is not None and y <= lead_from else None)
  return cluster.rows


def empty(rows, start=0.5):
  return sum(not (left or right or ahead) for t, left, right, ahead, _ in rows if t > start) / 100


class TestCutIn(unittest.TestCase):
  def test_no_gap(self):
    for speed in (0.5, 1.0, 1.8):
      for lead_from in (1.6, 1.0, 0.7, 0.3):
        before, after = cut_in(Cluster(hold=False), lead_from, 11, speed=speed), cut_in(Cluster(), lead_from, 11, speed=speed)
        self.assertEqual(empty(after), 0, (speed, lead_from, empty(before)))
        both = sum(left and ahead for _, left, _, ahead, _ in after) / 100
        self.assertLess(both, 2.0 if lead_from > 1.4 else 0.3, (speed, lead_from))  # hardly ever two pictures of it
        self.assertTrue(after[-1][3] and not after[-1][1])
    self.assertGreater(empty(cut_in(Cluster(hold=False))), 0.5)  # what it was

  def test_the_right_side(self):
    cluster = Cluster()
    for i in range(700):
      y = min(-3.4 + max(i / 100 - 2, 0), 0.0)
      cluster.step([radar(12, y, vy=1.0) if y < -1.2 else radar(12, y, number=7, source="frontRadar")], 12.0 if y > -0.5 else None)
    self.assertEqual(empty(cluster.rows), 0)

  def test_it_does_not_stay_for_ever(self):
    rows = cut_in(Cluster(), lead_from=None, seconds=12)  # openpilot never takes it
    self.assertFalse(rows[-1][1])
    cluster = Cluster()
    for i in range(900):  # gone while it comes in
      y = 3.4 - max(i / 100 - 2, 0)
      cluster.step([radar(18, y, vy=-1.0)] if y > 1.45 else [], None)
    self.assertLess(max(t for t, left, *_ in cluster.rows if left), 2 + 1.95 + 2.5)

  def test_other_cars_leave_as_before(self):
    for y in (3.4, 2.0):  # drives off beside us, or was always near the line
      rows = []
      for hold in (False, True):
        cluster = Cluster(hold)
        for i in range(600):
          cluster.step([radar(18, y)] if i < 300 else [], None)
        rows.append(cluster.rows)
      self.assertEqual(*rows)

  def test_comes_back_out(self):
    cluster = Cluster()
    for i in range(1200):
      t = i / 100
      y = 3.4 - max(t - 2, 0) if t < 4.4 else min(1.0 + (t - 4.4), 3.4)
      cluster.step([radar(18, y) if y > 1.2 else radar(18, y, number=7, source="frontRadar")], None)
    self.assertEqual(empty(cluster.rows), 0)
    self.assertEqual(cluster.hold.holds, {})

  def test_follows_the_measured_distance(self):
    cluster = Cluster()
    for i in range(500):
      y, d = max(3.4 - max(i / 100 - 2, 0), 0.0), 20 - i / 100
      cluster.step([radar(d, y, -1.0, -1.0) if y > 1.2 else radar(d, y, -1.0, number=7, source="frontRadar")], None)
      if i > 150 and cluster.rows[-1][1]:
        self.assertAlmostEqual(cluster.rows[-1][4], d, delta=1.5)


if __name__ == "__main__":
  unittest.main()
