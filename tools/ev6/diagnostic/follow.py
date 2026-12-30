"""How closely the wheel follows the model, by speed: for the setting "市區轉向緊跟模型" (Ev6CityDelay, ev6_angle_servo.py).

In curves: seconds and degrees that the wheel is behind the angle asked. On straight roads: how much the wheel moves to and fro. Only while openpilot steers
and nobody holds against it. Rows are those of turn_check.Reader.
"""
import numpy as np

BANDS = ((10, 43), (43, 70), (70, 80), (80, 200))  # km/h
STEP = 0.02          # s
LAGS = np.arange(0, 51)  # steps, up to 1 s
MARGIN = 1.0         # s around the driver's hand and the blinker that do not count
LEAST = 5.0          # s in one piece
CURVE = 4.0          # degrees that the asked angle has to change in a piece to show a delay
BEND = 4.0           # degrees that the asked angle has to hold on average over SLOW. Less is a straight road with small corrections, which a wheel does not all follow
STRAIGHT = 3.0       # degrees from the middle, less is a straight road
SLOW = 2.5           # s, slower movements are the road and not a wobble
ENOUGH_CURVE, ENOUGH_STRAIGHT = 15.0, 30.0  # s


def slow_part(x, width):
  """moving average, without the ends"""
  total = np.cumsum(np.insert(x, 0, 0.0))
  return (total[width:] - total[:-width]) / width


class Follow:
  def __init__(self):
    self.seconds = np.zeros(len(BANDS))
    self.curve, self.gap = np.zeros(len(BANDS)), np.zeros(len(BANDS))
    self.errors = np.zeros((len(BANDS), len(LAGS)))
    self.straight, self.wheel, self.asked = np.zeros(len(BANDS)), np.zeros(len(BANDS)), np.zeros(len(BANDS))
    self.delays, self.setting = [], None

  def delay(self, seconds):
    self.delays.append(seconds)

  def add(self, rows):
    """The rows of one segment: time, speed, angle, asked by the model, asked after the limits, torque, active, hand, blinker"""
    rows = rows[np.argsort(rows[:, 0], kind="stable")]
    t, v = rows[:, 0], rows[:, 1] * 3.6
    held = t[(rows[:, 7] > 0) | (rows[:, 8] > 0) | (rows[:, 6] < 1)]
    near = np.full(len(t), np.inf)
    if len(held):
      i = np.searchsorted(held, t)
      near = np.minimum(np.abs(t - held[np.minimum(i, len(held) - 1)]), np.abs(t - held[np.maximum(i - 1, 0)]))
    for band, (low, high) in enumerate(BANDS):
      inside = (v >= low) & (v < high) & (rows[:, 6] > 0)
      steps = np.diff(t, append=t[-1])
      self.seconds[band] += steps[inside & (steps < 0.2)].sum()
      good = np.flatnonzero(inside & (near > MARGIN))
      if len(good):
        for piece in np.split(good, np.flatnonzero((np.diff(good) > 1) | (np.diff(t[good]) > 0.2)) + 1):
          if t[piece[-1]] - t[piece[0]] >= LEAST:
            self.piece(band, t[piece], rows[piece, 2], rows[piece, 4])

  def piece(self, band, t, wheel, asked):
    even = np.arange(t[0], t[-1], STEP)
    wheel, asked = np.interp(even, t, wheel), np.interp(even, t, asked)
    width = round(SLOW / STEP)
    if np.ptp(asked) >= CURVE and len(even) > width and np.abs(slow_part(asked, width)).max() >= BEND:
      last = LAGS[-1]
      behind = np.array([asked[last - n:len(asked) - n] - wheel[last:] for n in LAGS])
      behind -= behind.mean(axis=1)[:, None]  # a steady difference is no delay
      self.errors[band] += (behind ** 2).sum(axis=1)
      self.gap[band] += np.abs(asked - wheel).sum() * STEP
      self.curve[band] += len(even) * STEP
    if np.abs(asked).max() < STRAIGHT and len(even) > 2 * width:
      half = width // 2
      for total, x in ((self.wheel, wheel), (self.asked, asked)):
        middle = slow_part(x, width)
        total[band] += ((x[half:half + len(middle)] - middle) ** 2).sum() * STEP
      self.straight[band] += (len(even) - width + 1) * STEP

  def report(self):
    bands = []
    for i, (low, high) in enumerate(BANDS):
      curve, straight = self.curve[i] >= ENOUGH_CURVE, self.straight[i] >= ENOUGH_STRAIGHT
      best = int(np.argmin(self.errors[i]))
      bands.append({"from": low, "to": high, "minutes": round(self.seconds[i] / 60, 1), "curveSeconds": round(self.curve[i]),
                    "lag": round(LAGS[best] * STEP, 2) if curve and best < len(LAGS) - 1 else None,
                    "gap": round(self.gap[i] / self.curve[i], 1) if curve else None, "straightSeconds": round(self.straight[i]),
                    "wobble": round(float(np.sqrt(self.wheel[i] / self.straight[i])), 2) if straight else None,
                    "asked": round(float(np.sqrt(self.asked[i] / self.straight[i])), 2) if straight else None})
    return {"on": self.setting, "learned": round(float(np.median(self.delays)), 2) if self.delays else None, "bands": bands}
