"""Which junctions of a route matter, out of what Valhalla says of each of its edges"""
import unittest
from types import SimpleNamespace as Obj

from openpilot.selfdrive.navigation import route_junctions as rj


def edge(begin, end=None, road="residential", a=0, b=1, nodes=(), light=False, internal=False):
  return {"begin_heading": begin, "end_heading": begin if end is None else end, "road_class": road, "begin_shape_index": a, "end_shape_index": b,
          "internal_intersection": internal, "traffic_signal": False, "end_node": {"intersecting_edges": list(nodes), "traffic_signal": light}}


def arm(heading, road="residential", drive="both", use="road"):
  return {"begin_heading": heading, "road_class": road, "driveability": drive, "use": use}


def judge(into, out, *arms, light=False):
  into = into | {"end_node": {"intersecting_edges": list(arms), "traffic_signal": light}}
  return rj.judge(into, out, [into["end_node"]], 100.0)


NORTH = edge(0)


class TestJunctions(unittest.TestCase):
  def test_our_road_ends(self):
    for out, other, way in ((90, 270, rj.RIGHT), (270, 90, rj.LEFT), (100, 280, rj.RIGHT)):
      j = judge(NORTH, edge(out), arm(other))
      self.assertEqual((j.role, j.way, j.matters, j.light), (rj.STEM, way, True, False))
    self.assertTrue(judge(NORTH, edge(90), arm(270), light=True).light)

  def test_our_road_goes_on(self):
    j = judge(NORTH, NORTH, arm(90))
    self.assertEqual((j.role, j.side, j.way, j.matters), (rj.THROUGH, rj.RIGHT, rj.ON, False))
    self.assertTrue(judge(NORTH, NORTH, arm(90, "primary")).matters)
    j = judge(NORTH, edge(270), arm(0))
    self.assertEqual((j.role, j.side, j.way, j.matters), (rj.THROUGH, rj.LEFT, rj.LEFT, True))
    self.assertFalse(judge(NORTH, edge(90), arm(0)).matters)

  def test_crossings(self):
    """Over a bigger road it is as if ours ended there. Over one like ours it goes on"""
    self.assertEqual(judge(NORTH, NORTH, arm(90, "primary"), arm(270, "primary")).role, rj.STEM)
    self.assertFalse(judge(NORTH, NORTH, arm(90), arm(270)).matters)

  def test_no_junction(self):
    self.assertIsNone(judge(NORTH, edge(90)))
    self.assertIsNone(judge(NORTH, NORTH, arm(90, use="pedestrian_crossing"), arm(270, drive="none"), arm(80, use="parking_aisle")))
    self.assertIsNone(judge(NORTH, NORTH, arm(20)))   # a fork
    self.assertIsNone(judge(NORTH, NORTH, arm(178)))  # the other half of our road
    self.assertIsNone(judge(NORTH, edge(90), arm(80)))  # a bend, twice the same road

  def test_divided_road(self):
    """Two nodes with a piece between them are one junction, and its edge is that of the first half"""
    line = [(120.0, 23.0), (120.0, 23.0009), (120.0, 23.00098), (119.999, 23.00098)]
    answer = {"shape": encode(line), "edges": [
      edge(0, a=0, b=1, nodes=[arm(90, "primary", "forward"), arm(270, "primary", "backward")]),
      edge(0, a=1, b=2, internal=True, nodes=[arm(90, "primary", "backward")]), edge(270, road="primary", a=2, b=3)]}
    found = rj.junctions(answer, 1000.0)
    self.assertEqual([(j.role, j.way) for j in found], [(rj.STEM, rj.LEFT)])
    self.assertAlmostEqual(found[0].at, 1100.1, delta=0.5)
    self.assertAlmostEqual(found[0].before, rj.half(2))

  def test_message(self):
    j = judge(NORTH, edge(270), arm(90, "primary"))
    nav = Obj(allManeuvers=[Obj(distance=9.0, type="slow", modifier="90"), Obj(**rj.entry(j, 40.0)), Obj(distance=1.0, type="junction", modifier="x|y")])
    self.assertEqual(rj.read_entries(nav), [j._replace(at=60.0, before=8.2)])

  def test_decode(self):
    line = [(120.2126, 22.9971), (120.21, 23.0), (120.1999, 22.95)]
    for a, b in zip(rj.decode(encode(line)), line, strict=True):
      self.assertAlmostEqual(a[0], b[0], places=6)
      self.assertAlmostEqual(a[1], b[1], places=6)


def encode(line):
  out, last = "", [0, 0]
  for lon, lat in line:
    for k, v in enumerate((round(lat * 1e6), round(lon * 1e6))):
      d, last[k] = v - last[k], v
      d = ~(d << 1) if d < 0 else d << 1
      while d >= 0x20:
        out += chr((0x20 | d & 0x1f) + 63)
        d >>= 5
      out += chr(d + 63)
  return out


if __name__ == "__main__":
  unittest.main()
