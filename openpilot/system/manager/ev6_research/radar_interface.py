"""Isolated EV6 display experiment. No car interface or radarTracks publisher."""
import json
import os

SERVICE = "customReservedRawData0"
TAG = "EV6_XY_V1"
BASES = (0x270, 0x288)
SIDES = {base + i: side for base, side in zip(BASES, ("L", "R")) for i in range(8)}
TTL = 250_000_000


class RadarInterface:
  def __init__(self):
    self.rows = {}
    self.last = None

  def update(self, event):
    if not event.valid:
      return None
    t = event.logMonoTime
    if self.last is not None and t < self.last:
      self.rows.clear()
      self.last = None
    changed = False
    for frame in event.can:
      a = frame.address
      if frame.src != 1 or a not in SIDES or len(frame.dat) != 32:
        continue
      word = int.from_bytes(frame.dat[8:11], "little")
      x = (word & 2047) / 10
      y = (((word >> 11 & 4095) ^ 2048) - 2048) / 20
      shown = 0 < x <= 60 and abs(y) <= 25
      prev = self.rows.get(a)
      # A slot can switch objects. This is a range derivative only.
      rate = None
      if shown and prev and prev["shown"] and 20_000_000 <= t - prev["t"] <= 150_000_000:
        rate = round((x - prev["x"]) * 1e9 / (t - prev["t"]), 2)
      self.rows[a] = dict(id=a, side=SIDES[a], t=t, x=x, y=y, dxdt=rate, shown=shown)
      changed = True
    if not changed or (self.last is not None and t - self.last < 40_000_000):
      return None
    self.last = t
    rows = [r for r in self.rows.values() if 0 <= t - r["t"] < TTL]
    return json.dumps(dict(schema=TAG, rows=rows), separators=(",", ":")).encode()


def read_points(payload):
  try:
    doc = json.loads(payload)
    if doc["schema"] != TAG:
      return {}
    return {r["id"]: (int(r["t"]), (float(r["x"]), float(r["y"])))
            for r in doc["rows"] if r["id"] in SIDES and r["shown"]
            and 0 < float(r["x"]) <= 60 and abs(float(r["y"])) <= 25}
  except (TypeError, ValueError, KeyError, OverflowError, RecursionError):
    return {}


def main():
  from openpilot.cereal import messaging
  os.nice(10)
  can = messaging.sub_sock("can", timeout=500)
  pub = messaging.PubMaster([SERVICE])
  radar = RadarInterface()
  while True:
    event = messaging.recv_one(can)
    if event is not None:
      payload = radar.update(event)
      if payload:
        msg = messaging.new_message(None, valid=True, logMonoTime=event.logMonoTime)
        msg.customReservedRawData0 = payload
        pub.send(SERVICE, msg)


if __name__ == "__main__":
  main()
