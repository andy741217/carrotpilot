"""Red and green lamps in drawn pictures: what counts, and what only shines"""
import unittest

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import traffic_light as tl

H, W, FOCAL = 760, 1344, 1141.5
RED, GREEN, SHOP, WHITE, YELLOW = (255, 30, 40), (0, 230, 170), (20, 230, 40), (250, 250, 250), (255, 190, 0)


class Picture:
  def __init__(self, ground=(8, 8, 10)):
    self.rgb = np.full((H, W, 3), ground, np.float32)

  def disc(self, x, y, r, colour):
    yy, xx = np.ogrid[:H, :W]
    self.rgb[(xx - x) ** 2 + (yy - y) ** 2 <= r ** 2] = colour
    return self

  def box(self, x, y, w, h, colour):
    self.rgb[y:y + h, x:x + w] = colour
    return self

  def lamps(self):
    r, g, b = np.moveaxis(self.rgb, 2, 0)
    y = 0.299 * r + 0.587 * g + 0.114 * b
    u, v = (b - y) / 1.772 + 128, (r - y) / 1.402 + 128
    return tl.lamps(np.rint(y).astype(np.uint8), np.rint(np.stack((u, v), 2)[::2, ::2]).clip(0, 255).astype(np.uint8))


class TestLamps(unittest.TestCase):
  def check(self, colour, picture, night=True):
    found, dark = picture.lamps()
    self.assertEqual(dark, night)
    self.assertEqual(found[0].colour if found else None, colour)
    return found

  def test_night(self):
    a = self.check("red", Picture().disc(600, 200, 12, RED))[0]
    self.assertTrue(abs(a.x + a.w / 2 - 600) < 3 and abs(a.y + a.h / 2 - 200) < 3)
    self.check("green", Picture().disc(600, 200, 12, GREEN))
    self.check("red", Picture().disc(600, 200, 14, RED).disc(600, 200, 7, WHITE))  # its heart is too bright for the camera
    self.assertEqual(len(self.check("green", Picture().disc(600, 200, 12, GREEN).disc(700, 260, 7, GREEN))), 2)

  def test_what_only_shines(self):
    for name, p in (("nothing", Picture()), ("shop", Picture().disc(600, 200, 12, SHOP)), ("street lamp", Picture().disc(600, 200, 12, WHITE)),
                    ("yellow", Picture().disc(600, 200, 12, YELLOW)), ("tail light", Picture().disc(600, 450, 12, RED)),
                    ("long sign", Picture().box(500, 200, 90, 16, GREEN)), ("part of a sign", Picture().disc(600, 200, 12, RED).box(560, 220, 90, 30, WHITE)),
                    ("letters", Picture().box(600, 100, 24, 24, RED).box(600, 134, 24, 24, RED).box(600, 168, 24, 24, RED))):
      with self.subTest(name):
        self.check(None, p)

  def test_day(self):
    sky = (150, 170, 200)
    self.check("red", Picture(sky).box(600, 200, 64, 18, (20, 20, 20)).disc(609, 209, 7, (230, 60, 70)), night=False)
    self.check("green", Picture(sky).box(600, 200, 64, 18, (20, 20, 20)).disc(655, 209, 7, (40, 220, 170)), night=False)
    self.check(None, Picture(sky).disc(609, 209, 7, (230, 60, 70)), night=False)  # no black box

  def test_speckles(self):
    noise = np.random.default_rng(1).integers(0, 255, (H, W), np.uint8)
    self.assertEqual(tl.lamps(noise, np.full((H // 2, W // 2, 2), 128, np.uint8))[0], [])

  def test_distance(self):
    at = lambda y: tl.distance(tl.Lamp("red", 1, 0, y, 0, 0), H, FOCAL, 0.0)  # noqa: E731
    self.assertAlmostEqual(at(380 - FOCAL * 3.8 / 30), 30, places=3)
    self.assertEqual(at(400), 300.0)


class TestTrafficLight(unittest.TestCase):
  def test_second(self):
    t, red, green = tl.TrafficLight(), [tl.Lamp("red", 50, 0, 0, 9, 9)], [tl.Lamp("green", 50, 0, 0, 9, 9)]
    self.assertEqual([t.update(red, 0.2 * i) for i in range(4)], [None, None, "red", "red"])
    self.assertEqual(t.update([], 0.8), "red")  # one miss
    self.assertEqual(t.update(green, 1.0), "red")
    self.assertEqual([t.update(green, 1.2 + 0.2 * i) for i in range(4)][-1], "green")
    self.assertEqual([t.update([], 2.0 + 0.2 * i) for i in range(6)][-1], None)


if __name__ == "__main__":
  unittest.main()
