#!/usr/bin/env python3
"""Asks the EV6's parking computer (0x7B1) which values it can tell, to find the distances of the ultrasonic sensors in cm.

It only reads (UDS service 0x22, in the session that the computer is in anyway): nothing is written, coded, started or cleared. It looks for
values only in P, and watches them in any gear, as the sensors are off in P, but only while the car stands: it stops by itself when the car moves.
openpilot has to be stopped, the car switched on.

  python3 tools/ev6/park_scan.py          find what answers (some minutes), then watch it
  python3 tools/ev6/park_scan.py --watch  watch what was found before"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

ASK, ANSWER = 0x7B1, 0x7B9
GEAR, WHEELS, ZONES = 0x130, 0xA0, 0x165
FOUND = Path("/data/park_out/park_values.json")
LOG = Path("/data/park_out/park_watch.csv")
RANGES = [(0x0100, 0x0400), (0xB000, 0xB100), (0xC000, 0xC200), (0xE000, 0xE100), (0xF000, 0xF200)]
QUIET = 0.06  # s without an answer
FRESH = 0.5   # s


class NotParked(Exception):
  pass


class Car:
  def __init__(self, panda, clock=time.monotonic):
    self.panda, self.clock = panda, clock
    self.bus, self.parked, self.still, self.zones = None, -9.0, -9.0, b""
    self.answers = []
    self.any_gear = False

  def read(self):
    now = self.clock()
    for address, data, bus in self.panda.can_recv() or []:
      data = bytes(data)
      if address == GEAR and len(data) == 16:
        self.parked = now if data[8] & 7 == 1 else -9.0
      elif address == WHEELS and len(data) == 24:
        self.still = now if not any(data[8:16]) else -9.0
      elif address == ZONES and len(data) == 24:
        self.zones = data[3:12]
      elif address == ANSWER and bus < 128 and data:
        self.answers.append((bus, data))

  def check(self):
    if self.clock() - (self.still if self.any_gear else min(self.parked, self.still)) > FRESH:
      raise NotParked

  def wait(self, seconds, done=lambda: False):
    end = self.clock() + seconds
    while self.clock() < end and not done():
      self.read()
      time.sleep(0.001)

  def ask(self, request, bus):
    """The whole answer, or None. ISO-TP of 8 byte frames"""
    self.check()
    self.answers.clear()
    self.panda.can_send(ASK, bytes([len(request), *request]).ljust(8, b"\x00"), bus)
    end, data, size, index = self.clock() + QUIET, b"", None, 1
    while self.clock() < end:
      self.read()
      while self.answers:
        source, frame = self.answers.pop(0)
        if source != bus:
          continue
        kind = frame[0] >> 4
        if kind == 0:
          answer = frame[1:1 + (frame[0] & 15)]
          if answer[:1] == b"\x7f" and answer[2:3] == b"\x78":  # it needs longer
            end = self.clock() + 1.0
            continue
          return answer
        if kind == 1:
          size, data, index = (frame[0] & 15) << 8 | frame[1], frame[2:], 1
          self.panda.can_send(ASK, b"\x30\x00\x00".ljust(8, b"\x00"), bus)
          end = self.clock() + 0.5
        elif kind == 2 and size is not None and frame[0] & 15 == index & 15:
          data, index = data + frame[1:], index + 1
          if len(data) >= size:
            return data[:size]
      time.sleep(0.001)
    return None

  def value(self, number):
    answer = self.ask(bytes([0x22, number >> 8, number & 255]), self.bus)
    return answer[3:] if answer and answer[0] == 0x62 and answer[1:3] == number.to_bytes(2, "big") else None

  def find(self):
    for obd in (False, True):
      self.panda.set_obd(obd)
      self.wait(0.3)
      for bus in (0, 1, 2):
        if self.ask(b"\x22\xf1\x00", bus):
          self.bus = bus
          return obd
    return None


def scan(car):
  found = {}
  for start, end in RANGES:
    print(f"0x{start:04X}-0x{end - 1:04X} ...", flush=True)
    for number in range(start, end):
      value = car.value(number)
      if value is not None:
        found[number] = value
        print(f"  0x{number:04X}: {value.hex(' ')}", flush=True)
  return found


def watch(car, numbers, log):
  car.any_gear = True
  last, start = {}, car.clock()
  log.write("s,value,data,zones\n")
  while True:
    for number in numbers:
      value = car.value(number)
      if value is not None and value != last.get(number):
        before = last.get(number)
        last[number] = value
        now = car.clock() - start
        log.write(f"{now:.2f},0x{number:04X},{value.hex()},{car.zones.hex()}\n")
        if before is not None:
          changed = [f"[{i}] {a}->{b}" for i, (a, b) in enumerate(zip(before, value, strict=False)) if a != b]
          print(f"{now:7.1f} s  0x{number:04X}  {'  '.join(changed)}", flush=True)
    log.flush()


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--watch", action="store_true")
  args = parser.parse_args()
  if subprocess.run(["pidof", "pandad"], capture_output=True).returncode == 0:
    sys.exit("openpilot is still running, stop it first")
  from opendbc.car.structs import CarParams
  from panda import Panda
  panda = Panda()
  try:
    panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)
    car = Car(panda)
    car.wait(1.0)
    car.check()
    if car.find() is None:
      sys.exit("the parking computer does not answer")
    print("the parking computer answers on bus", car.bus)
    FOUND.parent.mkdir(parents=True, exist_ok=True)
    if args.watch and FOUND.exists():
      numbers = [int(k) for k in json.loads(FOUND.read_text())]
    else:
      found = scan(car)
      FOUND.write_text(json.dumps({k: v.hex() for k, v in found.items()}))
      numbers = [k for k in found if k < 0xF000]
    print(f"{len(numbers)} values. Watching them, Ctrl+C ends", flush=True)
    if numbers:
      with LOG.open("w") as log:
        watch(car, numbers, log)
  except NotParked:
    print("stopped: the car moved or was switched off" if car.any_gear else "stopped: it has to be in P, standing, switched on")
  except KeyboardInterrupt:
    print("\ndone")
  finally:
    panda.set_safety_mode(CarParams.SafetyModel.noOutput)
    panda.close()


if __name__ == "__main__":
  main()
