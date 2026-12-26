import math
import re
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

from camera import VEHICLES, StockCamera, bits, lanes, vehicles

DBC = Path(__file__).resolve().parents[3] / "opendbc_repo/opendbc/dbc/hyundai_canfd_generated_carrot.dbc"


def pack(length, *fields):
  """(start, size, value) in little endian"""
  raw = 0
  for start, size, value in fields:
    raw |= (int(value) & ((1 << size) - 1)) << start
  return raw.to_bytes(length, "little")


def lines(left, right, curvature=0.0, quality=3, lead=0.0):
  fields = []
  for q, y, c, value in ((24, 29, 64, left), (96, 101, 128, right)):
    fields += [(q, 3, quality), (y, 14, round(value / 0.0039625)), (c, 16, round(curvature / 1e-6))]
  return pack(32, *fields, (192, 8, lead > 0), (212, 12, round(lead / 0.05)))


def frame(address, dat, src=2):
  return Obj(address=address, dat=dat, src=src)


def model(left, right, prob=0.9):
  return Obj(laneLineProbs=[prob] * 4, laneLines=[Obj(y=[y]) for y in (-5.0, left, right, 5.0)])


class TestCamera(unittest.TestCase):
  def drive(self, sign=1, offset=0.0, noise=0.0, unknown=False):
    """The same lane for the model and the camera of the car, which sits offset to the side"""
    camera = StockCamera()
    for i in range(400):
      t, centre = i * 0.2, 0.4 * math.sin(i / 9)
      seen = centre + offset + noise * math.sin(i * 7.7)
      camera.can(t, [frame(0x1B5, lines(sign * (seen - 1.75), sign * (seen + 1.75), 0.002 * math.sin(i / 30), lead=30.0)),
                     frame(0x2A4, pack(24, (40, 4, 2), (44, 4, 1), (48, 4, 2), (52, 4, 1), (80, 10, round((centre - 1.75) * 100) if unknown else 0)))])
      camera.model(t + 0.02, model(centre - 1.75, centre + 1.75), 20.0, 0.002 * math.sin(i / 30))
      camera.radar(t + 0.03, Obj(present=True, radar=True, dRel=29.0, yRel=0.0))
    return camera.report()

  def test_the_same_lane(self):
    for sign in (1, -1):  # whichever way is positive
      seen = self.drive(sign, offset=0.3)["lanes"]
      self.assertEqual((seen["widthCamera"], seen["widthModel"], seen["agree"], seen["bend"]), (3.5, 3.5, 1.0, 1.0))
      self.assertLess(seen["differ"], 0.02)

  def test_another_lane(self):
    self.assertLess(self.drive(noise=3.0)["lanes"]["agree"], 0.5)

  def test_colours_and_lead(self):
    report = self.drive()
    self.assertEqual((report["colours"]["left"], report["colours"]["right"]), ([["黃", 100]], [["白", 100]]))
    self.assertEqual((report["kinds"]["left"], report["lead"]["differ"]), ([["代碼 2", 100]], 1.0))

  def test_unknown_bits_that_follow_the_line(self):
    self.assertEqual(self.drive()["guesses"], [])
    found = self.drive(unknown=True)["guesses"]
    self.assertEqual([(g["bits"], g["like"], g["scale"]) for g in found], [("80|10", "左線位置", 0.01)])

  def test_our_own_frames_do_not_count(self):
    camera = StockCamera()
    camera.can(1.0, [frame(0x2A4, pack(24, (48, 4, 2)), src=129), frame(0x1B5, b"short"), frame(0x1B5, lines(-2, 2), src=192)])
    report = camera.report()
    self.assertEqual((report["colours"]["left"], report["lanes"], report["quality"]), ([], None, None))
    self.assertIn("只有 5 bytes", report["why"])
    self.assertEqual([m["frames"] for m in report["messages"] if m["id"] == "0x2A4"], [0])

  def test_a_shorter_message_is_read_too(self):
    camera = StockCamera()
    for i in range(50):
      camera.can(i * 0.25, [frame(0x1B5, lines(-1.7, 1.8)[:24])])
      camera.model(i * 0.25 - 0.01, model(-1.75, 1.75), 20.0, 0.0)  # written after the CAN, but older
      camera.radar(i * 0.25, Obj(present=True, radar=True, dRel=30.0, yRel=0.0))
    report = camera.report()
    self.assertEqual((report["lanes"]["samples"], report["lanes"]["widthCamera"], report["lead"], report["why"]), (50, 3.5, None, None))
    self.assertEqual([m["bytes"] for m in report["messages"] if m["id"] == "0x1B5"], [24])
    self.assertEqual(report["examples"][0], ["0x1B5", lines(-1.7, 1.8)[:24].hex()])

  def test_it_says_why_there_is_nothing(self):
    camera = StockCamera()
    self.assertIn("沒有 0x1B5", camera.report()["why"])
    camera.can(1.0, [frame(0x1B5, lines(-1.7, 1.8))])
    self.assertIn("沒有模型", camera.report()["why"])
    camera.model(1.0, model(-1.75, 1.75), 2.0, 0.0)
    self.assertIn("100% 的時間低於 18", camera.report()["why"])

  def test_speed_limits(self):
    camera = StockCamera()
    for t, value in enumerate((0, 50, 50, 255, 110)):
      camera.can(t, [frame(0x1FA, pack(32, (33, 8, value)))])
    self.assertEqual([x[1] for x in camera.limits], [None, 50, None, 110])

  @staticmethod
  def lights(*seen):
    """seen: (middle in degrees, width in degrees, code). Empty places have the default angle"""
    fields = []
    for i, (a, b, code) in enumerate(VEHICLES):
      left, right, c = (seen[i][0] - seen[i][1] / 2, seen[i][0] + seen[i][1] / 2, seen[i][2]) if i < len(seen) else (26.0, 26.0, 0)
      fields += [(a, 9, round((left + 25) * 10)), (b, 9, round((right + 25) * 10)), (code, 4, c)]
    return pack(32, *fields)

  def test_vehicles_of_the_headlights(self):
    self.assertEqual(vehicles(int.from_bytes(self.lights(), "little")), [])
    found = vehicles(int.from_bytes(self.lights((-5, 2, 3), (4, 1, 9)), "little"))
    self.assertEqual([[round(x, 1) for x in v] for v in found], [[-6.0, -4.0, 3], [3.5, 4.5, 9]])
    self.assertEqual(len(vehicles(int.from_bytes(self.lights(*[(i - 5, 1, i) for i in range(10)]), "little"))), 10)

  def test_the_radar_has_them_too(self):
    for sign in (1, -1):
      camera = StockCamera()
      for i in range(200):
        t = i * 0.25
        # a car 1.8 m wide, 28 m ahead and 3.5 m to the left, and a scooter 0.7 m wide at 18 m, 1 m to the right
        angle = [math.degrees(math.atan2(x, d + 2)) for x, d in ((-3.5, 28), (1.0, 18))]
        width = [2 * math.degrees(math.atan(w / 2 / (d + 2))) for w, d in ((1.8, 28), (0.7, 18))]
        camera.can(t, [frame(0x2BA, self.lights((sign * angle[0], width[0], 6), (sign * angle[1], width[1], 4)))])
        camera.tracks(t + 0.01, [Obj(measured=True, dRel=28.0, yRel=3.5), Obj(measured=True, dRel=18.0, yRel=-1.0)])
      report = camera.report()
      seen = report["headlights"]
      self.assertEqual((report["vehicles"], seen["found"], seen["narrow"], seen["wide"]), (2.0, 100, 50, 0))
      self.assertEqual(seen["chance"], 0)
      self.assertEqual(seen["codes"], [[4, 18], [6, 28]])

  def test_the_car_ahead_of_the_radar(self):
    for sign in (1, -1):
      camera = StockCamera()
      for i in range(200):
        t, away, aside = i * 0.25, 20 + i / 10, 3 * math.sin(i / 10)
        angle, width = sign * math.degrees(math.atan2(-aside, away + 2)), 2 * math.degrees(math.atan(0.9 / (away + 2)))
        camera.can(t, [frame(0x2BA, self.lights((angle, width, 9 if away < 30 else 7)))])
        camera.radar(t + 0.01, Obj(present=True, radar=True, dRel=away, yRel=aside))
      seen = camera.report()["ahead"]
      self.assertEqual((seen["samples"], seen["agree"], seen["width"][1], [c[0] for c in seen["codes"]]), (200, float(sign), 1.8, [7, 9]))
      self.assertLess(seen["differ"], 0.2)

  def test_two_vehicles_are_not_the_car_ahead(self):
    camera = StockCamera()
    for i in range(100):
      camera.can(i * 0.25, [frame(0x2BA, self.lights((3, 2, 1), (-3, 2, 1)))])
      camera.radar(i * 0.25, Obj(present=True, radar=True, dRel=30.0, yRel=0.0))
    self.assertEqual(camera.report()["ahead"], None)

  def test_vehicles_that_the_radar_does_not_have(self):
    camera = StockCamera()
    for i in range(200):
      camera.can(i * 0.25, [frame(0x2BA, self.lights((10, 2, 1)))])
      camera.tracks(i * 0.25 + 0.01, [Obj(measured=True, dRel=50.0, yRel=0.0)])
    self.assertEqual((camera.report()["headlights"]["found"], camera.report()["headlights"]["width"]), (0, None))

  def test_an_old_message_is_not_compared(self):
    camera = StockCamera()
    camera.can(1.0, [frame(0x1B5, lines(-1.7, 1.7))])
    camera.model(1.5, model(-1.7, 1.7), 20.0, 0.0)
    self.assertEqual(camera.samples, [])

  @unittest.skipUnless(DBC.is_file(), "needs opendbc_repo")
  def test_the_places_are_those_of_the_dbc(self):
    block = re.search(r"^BO_ 437 .*?^$", DBC.read_text(errors="replace"), re.M | re.S).group()
    places = {name: (int(a), int(b), float(c)) for name, a, b, c in re.findall(r"SG_ (\w+) : (\d+)\|(\d+)@1[+-] \(([^,]+),", block)}
    for side in ("left", "right"):
      for key, name in (("quality", "QUAL"), ("y", "POSITION"), ("angle", "HEADING"), ("curvature", "CURVATURE")):
        start, size, scale = places[f"{side.upper()}_{name}"]
        raw = 1 << start
        self.assertAlmostEqual(lanes(raw)[side][key], scale, msg=name)
        self.assertEqual(sum(v != 0 for s in ("left", "right") for v in lanes(raw)[s].values()), 1)
        self.assertEqual(bits(raw << size, start, size), 0)
    block = re.search(r"^BO_ 698 .*?^$", DBC.read_text(errors="replace"), re.M | re.S).group()
    starts = {name: (int(a), int(b)) for name, a, b in re.findall(r"SG_ IFSref_Veh(\w+)Val : (\d+)\|(\d+)@1", block)}
    for i, place in enumerate(VEHICLES, 1):
      self.assertEqual([starts[f"{name}{i}"] for name in ("LftAngl", "RtAngl", "Dst")], [(place[0], 9), (place[1], 9), (place[2], 4)])
    self.assertAlmostEqual(lanes(1 << places["LEAD_DISTANCE"][0])["lead"], places["LEAD_DISTANCE"][2])


if __name__ == "__main__":
  unittest.main()
