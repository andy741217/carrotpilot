"""One list of every vehicle around us: one number from ahead to behind, whoever sees it, and what does not belong into it"""
import math
import random
import unittest
from types import SimpleNamespace as Obj

from openpilot.cereal import messaging
from openpilot.selfdrive.car import all_around as aa
from openpilot.selfdrive.car.all_aroundd import frames, message
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import turn_rate


def put(size, *fields):
  value = 0
  for start, n, v in fields:
    value |= (round(v) & ((1 << n) - 1)) << start
  return value.to_bytes(size, "little")


def corner(number, x, y, ahead, left, length=4.4, state=2, guess=0):
  """x, y: its middle. Speeds over the ground"""
  return put(24, (24, 6, number), (41, 7, length * 10), (58, 2, state), (61, 1, guess), (64, 12, x * 10), (76, 11, (y - 0.3) * 10),
             (128, 10, math.hypot(ahead, left) * 10), (138, 9, math.degrees(math.atan2(left, ahead))))


def front(*ones):
  """(m to its rear, m to the left, m/s faster than us, state)"""
  return put(32, *(f for i, (d, y, v, state) in enumerate(ones) for f in ((128 * i + 52, 3, state), (128 * i + 64, 12, d * 20),
                                                                         (128 * i + 76, 12, (y - 0.25) * 20), (128 * i + 88, 14, v * 100))))


def camera(d, y, v, side=0.0, kind=2):
  return put(32, (24, 7, 50), (60, 3, kind), (64, 13, d * 20), (78, 12, (y + 102.4) * 20), (91, 12, (v + 100) * 20), (104, 10, (side + 25) * 20))


class Road:
  """Cars: [x of the middle, y, m/s ahead, m/s to the left, who sees it]"""
  def __init__(self, *cars, v=15.0, steer=0.0, share=0.9, noise=0.0):
    self.cars, self.v, self.steer, self.share, self.noise = [Obj(x=c[0], y=c[1], ahead=c[2], left=c[3], who=c[4], length=4.4, kind=2) for c in cars], v, steer, share, noise
    self.around, self.t, self.random = aa.AllAround(), 10.0, random.Random(1)

  def cycle(self):
    self.t += 0.05
    turn, off = turn_rate(self.v, self.steer), lambda: self.random.gauss(0, self.noise)
    for i, c in enumerate(self.cars):
      c.x, c.y = c.x + (c.ahead - self.v + turn * c.y) * 0.05, c.y + (c.left - turn * (c.x + aa.AXLE)) * 0.05
      d, v = c.x - c.length / 2, c.ahead - self.v + turn * c.y
      if c.who & aa.CORNER:
        for address, number in ((0x279, 10), (0x241, 30)):
          self.around.frame(self.t, address + i, corner(number + i, c.x + off(), c.y + off(), c.ahead, c.left, c.length))
      if c.who & aa.FRONT and d > 1.0:
        self.around.frame(self.t, 0x210 + i, front((d + off(), c.y + off(), v, 3), (0, 0, 0, 0)))
      if c.who & aa.CAMERA and d > 1.0:
        self.around.frame(self.t, 0x180 + i, camera(d * self.share + off(), c.y, v, c.left - turn * (c.x + aa.AXLE), c.kind))
    return [k for k in self.around.step(self.t, self.v, self.steer) if k.sure()]

  def go(self, seconds):
    for _ in range(round(seconds * 20)):
      out = self.cycle()
    return out


ALL = aa.FRONT | aa.CORNER | aa.CAMERA


class TestAllAround(unittest.TestCase):
  def test_one_number_from_ahead_to_behind(self):
    for y in (3.4, -3.4):
      for noise in (0.0, 0.2):
        road, seen = Road([60.0, y, 9.0, 0.0, ALL], noise=noise), []
        for _ in range(300):
          out = road.cycle()
          self.assertLessEqual(len(out), 1)
          seen += [(k.number, abs(k.x - road.cars[0].x), abs(k.y - y)) for k in out]
        self.assertEqual(len({q[0] for q in seen}), 1)
        self.assertGreater(len(seen), 290)
        self.assertLess(max(q[1] for q in seen), 1.0)
        self.assertLess(max(q[2] for q in seen), 0.6)

  def test_each_alone_finds_it(self):
    for who, x in ((aa.FRONT, 40.0), (aa.CORNER, -40.0), (aa.CAMERA, 30.0)):
      k, = Road([x, 3.4, 15.0, 0.0, who], share=1.0).go(1)
      self.assertAlmostEqual(k.x, x, delta=0.5)
      self.assertEqual(k.sources(11.0), who)

  def test_the_radars_say_where_and_the_camera_goes_on_from_there(self):
    road = Road([62.0, 0.0, 15.0, 0.0, aa.FRONT | aa.CAMERA], share=0.87)
    first, = road.go(3)
    self.assertAlmostEqual(first.x, 62.0, delta=0.5)
    self.assertEqual(first.kind, aa.CAR)
    road.cars[0].who = aa.CAMERA
    for _ in range(60):
      k, = road.cycle()
      self.assertEqual(k.number, first.number)
      self.assertAlmostEqual(k.x, 62.0, delta=1.2)

  def test_goes_on_while_nobody_sees_it(self):
    road = Road([2.0, 3.4, 17.0, 0.0, aa.CORNER])
    number = road.go(1)[0].number
    road.cars[0].who = 0
    k, = road.go(0.9)
    self.assertEqual((k.number, k.sources(road.t)), (number, 0))
    self.assertAlmostEqual(k.x, road.cars[0].x, delta=0.5)
    self.assertEqual(road.go(0.5), [])

  def test_two_cars_are_two(self):
    for a, b in (((30.0, 3.4), (30.0, 0.0)), ((30.0, 0.0), (36.0, 0.0)), ((-20.0, 3.4), (-27.0, 3.4)), ((20.0, -3.4), (20.0, 3.4))):
      with self.subTest(a=a, b=b):
        self.assertEqual(len(Road([*a, 15.0, 0.0, ALL], [*b, 15.0, 0.0, ALL], share=1.0, noise=0.1).go(3)), 2)

  def test_across_us(self):
    road = Road([15.0, 20.0, 0.0, -10.0, aa.CORNER], v=0.0)
    first, = road.go(0.5)
    k, = road.go(2)
    self.assertEqual(k.number, first.number)
    self.assertAlmostEqual(k.left, -10.0, delta=0.5)
    self.assertAlmostEqual(k.y, road.cars[0].y, delta=0.8)

  def test_while_we_turn(self):
    road = Road([15.0, 3.4, 6.0, 0.0, ALL], v=6.0, steer=200.0)
    number = road.go(0.5)[0].number
    for _ in range(40):
      out = road.cycle()
      self.assertEqual([k.number for k in out], [number])
      self.assertLess(math.hypot(out[0].x - road.cars[0].x, out[0].y - road.cars[0].y), 1.0)

  def test_the_roadside_stays_out(self):
    for y in (2.0, 5.0, -4.0):
      self.assertEqual(Road([40.0, y, 0.0, 0.0, aa.FRONT]).go(2), [])
      self.assertEqual(Road([40.0, y, 0.0, 0.0, aa.CORNER]).go(2), [])
    parked, = Road([30.0, -4.0, 0.0, 0.0, aa.CAMERA], v=5.0).go(1)  # but the camera knows a parked car
    self.assertLess(parked.speed, 0.5)

  def test_the_roadside_of_a_motorway(self):
    """2027-01-01: 50 of 90 numbers in two minutes were a rail or a sign, and one car twice"""
    fast = 26.0
    for car in ([10.0, 3.3, 2.7, 0.0, aa.FRONT], [5.0, -15.0, 2.7, 0.0, aa.CORNER], [57.0, -19.0, 0.5, 0.0, aa.CAMERA]):
      self.assertEqual(Road(car, v=fast, share=1.0).go(0.6), [], car)
    # one beside us that only the camera sees: none, unless the corner radars are silent
    self.assertEqual(len(Road([6.0, -5.0, 24.0, 0.0, aa.CAMERA], [-60.0, 0.0, 26.0, 0.0, aa.CORNER], v=fast, share=1.0).go(0.6)), 1)
    self.assertEqual(len(Road([6.0, -5.0, 24.0, 0.0, aa.CAMERA], v=fast, share=1.0).go(0.6)), 1)
    # a slow one in our way, one in the next lane, a car beside us, a stopped one ahead
    for car in ([60.0, 0.0, 3.0, 0.0, aa.FRONT], [60.0, 3.5, 3.0, 0.0, aa.CORNER], [5.0, -3.5, 24.0, 0.0, aa.CORNER], [50.0, 0.0, 0.0, 0.0, aa.CAMERA]):
      self.assertEqual(len(Road(car, v=fast, share=1.0).go(0.6 if car[4] != aa.FRONT else 1.9)), 1, car)
    road = Road([6.0, -3.0, 24.0, 0.0, aa.CAMERA], [-60.0, 0.0, 26.0, 0.0, aa.CORNER], v=fast, share=1.0)
    road.cars[0].kind = aa.SCOOTER  # the radars may miss it
    self.assertEqual(len(road.go(0.6)), 2)
    self.assertEqual(len(Road([10.0, -5.0, 2.7, 0.0, aa.CORNER], v=8.0).go(0.6)), 1)  # in town nothing changes

  def test_one_report_is_no_vehicle_that_we_lost(self):
    road = Road([40.0, 3.4, 15.0, 0.0, aa.CORNER])
    road.cycle()
    road.cars[0].who = 0
    road.go(0.35)
    self.assertEqual(road.around.vehicles, [])

  def test_what_stands_is_told(self):
    road = Road([40.0, 5.0, 0.0, 0.0, aa.FRONT], [30.0, -6.0, 0.0, 0.0, aa.CORNER], [25.0, 0.0, 15.0, 0.0, aa.CORNER], [20.0, -4.0, 0.0, 0.0, aa.CAMERA])
    road.cycle()
    self.assertEqual(sorted({(round(x), round(y)) for x, y in road.around.standing}), [(29, -6), (37, 5)])
    self.assertEqual(list(message(road.around, road.t).as_reader().allAround.still), [round(10 * q) for p in road.around.standing for q in p])

  def test_what_the_corner_radars_doubt(self):
    """Film of 2027-01-01: a car on the slip road was there three times, and one far ahead twice"""
    def shown(x, y, sure, seconds=1.0, v=24.0):
      road = Road([x, y, v, 0.0, aa.CORNER], v=v)
      frame = road.around.frame
      road.around.frame = lambda t, a, data: frame(t, a, (int.from_bytes(data, "little") | sure << 31).to_bytes(24, "little"))
      return len(road.go(seconds))
    self.assertEqual([shown(80.0, -20.0, s) for s in (1, 6, 8, 10)], [0, 0, 1, 1])
    self.assertEqual([shown(20.0, -14.0, s) for s in (4, 10)], [0, 1])
    for x, y in ((-80.0, -3.5), (-30.0, 3.5), (0.0, 3.5), (20.0, -3.5), (30.0, 0.0)):  # behind, beside and close ahead it counts at once
      self.assertEqual(shown(x, y, 1, 0.3), 1)
    self.assertEqual(shown(20.0, -14.0, 1, 0.3, v=10.0), 1)  # in town too

  def test_one_far_ahead_is_not_there_twice(self):
    for off, want in ((-2.9, 1), (-6.0, 2)):
      road = Road([60.0, 0.0, 24.0, 0.0, aa.FRONT], [60.5, off, 24.0, 0.0, aa.CORNER], v=24.0)
      frame = road.around.frame
      road.around.frame = lambda t, a, data, f=frame: f(t, a, (int.from_bytes(data, "little") | 10 << 31).to_bytes(24, "little") if len(data) == 24 else data)
      self.assertEqual(len(road.go(1.0)), want)
    near = Road([25.0, 0.0, 24.0, 0.0, aa.FRONT], [25.5, -2.9, 24.0, 0.0, aa.CORNER], v=24.0)  # not where it matters
    self.assertEqual(len(near.go(1.0)), 2)

  def test_speeding_up(self):
    road = Road([-40.0, 3.4, 15.0, 0.0, aa.CORNER])
    for _ in range(40):
      road.cars[0].ahead += 0.1
      k = road.cycle()
    self.assertAlmostEqual(k[0].accel(), 2.0, delta=0.4)

  def test_empty_broken_and_other_frames(self):
    around = aa.AllAround()
    around.frame(1.0, 0x279, put(24, (64, 12, 2047)))
    around.frame(1.0, 0x210, bytes(32))
    around.frame(1.0, 0x180, bytes(8))
    around.frame(1.0, 0x180, bytes(32))
    self.assertEqual(around.step(1.0, 10.0, 0.0), [])
    self.assertEqual([around.alive(s, 1.1) for s in (aa.FRONT, aa.CORNER, aa.CAMERA)], [True, True, True])
    self.assertFalse(around.alive(aa.CORNER, 1.5))

  def test_after_a_gap_it_begins_anew(self):
    road = Road([20.0, 3.4, 15.0, 0.0, ALL])
    road.go(1)
    self.assertEqual(road.around.step(road.t + 2.0, 15.0, 0.0), [])

  def test_the_message(self):
    road = Road([20.0, 3.4, 16.0, 0.0, ALL])
    road.go(1)
    around = Around()
    around.take(message(road.around, road.t).as_reader().allAround, road.t)
    self.assertTrue(around.alive(road.t + 0.1))
    v, = around.vehicles
    self.assertEqual((v.sure, v.sources, v.kind), (True, ALL, 2))
    self.assertAlmostEqual(v.ahead, 16.0, delta=0.2)

  def test_which_frames(self):
    event = messaging.new_message("can", 5)
    for frame, (address, size, bus) in zip(event.can, ((0x279, 24, 1), (0x279, 24, 2), (0x180, 8, 0), (0x180, 32, 1), (0x100, 24, 1)), strict=True):
      frame.address, frame.dat, frame.src = address, bytes(size), bus
    self.assertEqual([a for a, _ in frames(event.as_reader())], [0x279, 0x180])


if __name__ == "__main__":
  unittest.main()
