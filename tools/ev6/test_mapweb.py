"""Offline tests for the phone map server."""
import http.client
import importlib.util
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

spec = importlib.util.spec_from_file_location("mapweb_server", Path(__file__).resolve().parents[2] / "openpilot/system/mapweb/server.py")
server = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = server
spec.loader.exec_module(server)


class Sm(dict):
  def __init__(self, **messages):
    super().__init__(messages)
    self.seen = self.alive = self.valid = {name: name in messages for name in server.SERVICES}
    self.logMonoTime = dict.fromkeys(server.SERVICES, int(9.98e9))


def car_state():
  return Obj(vEgo=10.0, vEgoCluster=10.2, vCruiseCluster=50.0, leftBlindspot=False, rightBlindspot=True)


class TestSnapshot(unittest.TestCase):
  def snapshot(self, sm):
    with tempfile.TemporaryDirectory() as root:
      return json.loads(server.Snapshot(root, 1.52, True).update(sm, 10.0))

  def test_nothing_running(self):
    self.assertFalse(self.snapshot(Sm())["live"])

  def test_missing_parts(self):
    out = self.snapshot(Sm(carState=car_state()))
    self.assertEqual((out["speed"], out["set"], out["blind"], out["engaged"]), (37, 50, [0, 1], False))
    self.assertEqual(out["notes"], ["RADAR OFF", "NO GPS"])

  def test_vehicles(self):
    errors = Obj(**dict.fromkeys(server.RADAR_ERRORS, False))
    points = [Obj(radarSource="frontRadar", trackId=1, dRel=20.0, yRel=0.1, vRel=0.0),
              Obj(radarSource="frontRadar", trackId=2, dRel=float("nan"), yRel=0, vRel=0)]
    out = self.snapshot(Sm(carState=car_state(), radarTracks=Obj(errors=errors, points=points[:1], displayPoints=points)))
    self.assertEqual(out["vehicles"], [[20.0, 0.1, "front", 0]])


class TestServer(unittest.TestCase):
  def setUp(self):
    self.made = 0

    def make():
      self.made += 1
      return lambda: (b'{"live":true}', (1, b'{"id":1,"roads":[]}'))
    self.feed = server.Feed(make)
    self.http = server.Server(("127.0.0.1", 0), server.make_handler(self.feed))
    threading.Thread(target=self.http.serve_forever, daemon=True).start()
    self.addCleanup(self.http.server_close)
    self.addCleanup(self.http.shutdown)

  def get(self, path, host="192.168.1.108:8099"):
    connection = http.client.HTTPConnection("127.0.0.1", self.http.server_port, timeout=3)
    self.addCleanup(connection.close)
    connection.request("GET", path, headers={"Host": host})
    return connection.getresponse()

  def test_page_and_errors(self):
    self.assertIn(b"<canvas", self.get("/").read())
    self.assertEqual(self.get("/../server.py").status, 404)
    self.assertEqual(self.get("/", "example.com").status, 403)
    self.assertEqual(self.made, 0)  # looking at the page alone reads nothing from the car

  def test_feed_shares_one_reader(self):
    streams = [self.get("/feed") for _ in range(server.MAX_CLIENTS)]
    for stream in streams:
      self.assertEqual([stream.readline() for _ in range(4)], [b"event: roads\n", b'data: {"id":1,"roads":[]}\n', b"\n", b'data: {"live":true}\n'])
    self.assertEqual(self.get("/feed").status, 503)
    self.assertEqual(self.made, 1)
    for stream in streams:
      stream.close()
    deadline = time.monotonic() + 5
    while self.feed.clients and time.monotonic() < deadline:
      time.sleep(0.05)
    self.assertEqual(self.feed.clients, 0)


if __name__ == "__main__":
  unittest.main()
