import io
import unittest

from tools.ev6 import park_scan
from tools.ev6.park_scan import ANSWER, ASK, GEAR, WHEELS, Car, NotParked


class FakePanda:
  """A car whose parking computer is on `bus` and knows `values`"""
  def __init__(self, values, bus=1):
    self.values, self.bus, self.queue, self.sent = values, bus, [], []
    self.gear, self.speed, self.rest = 1, 0, []

  def set_obd(self, obd):
    pass

  def can_send(self, address, data, bus):
    self.sent.append((address, bytes(data), bus))
    if bus != self.bus:
      return
    if data[0] >> 4 == 3:
      self.queue += self.rest
      return
    request = data[1:1 + data[0]]
    value = self.values.get(int.from_bytes(request[1:3], "big"))
    answer = b"\x62" + request[1:3] + value if value is not None else b"\x7f\x22\x31"
    if len(answer) < 8:
      self.queue.append((ANSWER, bytes([len(answer)]) + answer, bus))
    else:
      self.queue.append((ANSWER, bytes([0x10, len(answer)]) + answer[:6], bus))
      self.rest = [(ANSWER, bytes([0x20 | (i // 7 + 1) & 15]) + answer[6 + i:13 + i], bus) for i in range(0, len(answer) - 6, 7)]

  def can_recv(self):
    gear, wheels = bytearray(16), bytearray(24)
    gear[8], wheels[8] = self.gear, self.speed
    out, self.queue = [(GEAR, gear, 0), (WHEELS, wheels, 0), *self.queue], []
    return out


class TestParkScan(unittest.TestCase):
  def setUp(self):
    self.ranges, park_scan.RANGES = park_scan.RANGES, [(0x0100, 0x0110)]

  def tearDown(self):
    park_scan.RANGES = self.ranges

  def car(self, values):
    panda = FakePanda({0xF100: b"CV1  ADAS_PRK AEL 1.00", **values})
    car = Car(panda)
    car.wait(0.01)
    return panda, car

  def test_it_finds_values_and_only_reads(self):
    values = {0x0101: b"\x05\x06", 0x0105: bytes(range(40))}
    panda, car = self.car(values)
    self.assertIsNotNone(car.find())
    self.assertEqual(car.bus, 1)
    self.assertEqual(park_scan.scan(car), values)
    for address, data, _ in panda.sent:
      self.assertEqual(address, ASK)
      self.assertTrue(data[:2] == b"\x03\x22" or data[:1] == b"\x30", data.hex())  # read a value, or go on with a long answer

  def test_only_in_park(self):
    for gear, speed in ((4, 0), (2, 0), (1, 9)):
      panda, car = self.car({})
      car.find()
      panda.gear, panda.speed = gear, speed
      car.wait(0.01)
      count = len(panda.sent)
      with self.assertRaises(NotParked):
        car.value(0x0101)
      self.assertEqual(len(panda.sent), count)

  def test_watching_in_any_gear_but_never_while_moving(self):
    panda, car = self.car({0x0101: b"\x10"})
    car.find()
    car.any_gear = True
    panda.gear = 2
    car.wait(0.01)
    self.assertEqual(car.value(0x0101), b"\x10")
    panda.speed = 9
    car.wait(0.01)
    with self.assertRaises(NotParked):
      car.value(0x0101)

  def test_watching_writes_what_changes(self):
    panda, car = self.car({0x0101: b"\x10"})
    car.find()
    log, calls, value = io.StringIO(), [], car.value

    def step(number):
      calls.append(number)
      if len(calls) == 3:
        panda.values[0x0101] = b"\x20"
      if len(calls) == 6:
        raise KeyboardInterrupt
      return value(number)
    car.value = step
    with self.assertRaises(KeyboardInterrupt):
      park_scan.watch(car, [0x0101], log)
    self.assertEqual([line.split(",")[2] for line in log.getvalue().splitlines()[1:]], ["10", "20"])


if __name__ == "__main__":
  unittest.main()
