"""A stalled deviceState must not disengage, a missing one must. Uses the real checks without the compiled message queue."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "openpilot"


class MovingAverage:
  def __init__(self, size):
    self.size, self.values = size, []

  def add_value(self, value):
    self.values = (self.values + [value])[-self.size:]

  def get_average(self):
    return sum(self.values) / len(self.values)

  @property
  def count(self):
    return len(self.values)


def run(stall, ignore_avg_freq):
  """Returns (avg freq alert, missing alert) seen at any time around the stall."""
  source = (ROOT / "cereal/messaging/__init__.py").read_text()
  tracker_code = source[source.index("class FrequencyTracker"):source.index("class SubMaster")]
  space = {"MovingAverage": MovingAverage}
  exec(tracker_code, space)  # noqa: S102
  tracker = space["FrequencyTracker"](2.0, 100.0, False)
  sends = [i * 0.5 for i in range(60)]
  sends += [sends[-1] + stall + i * 0.5 for i in range(20)]
  slow = missing = False
  for now, following in zip(sends, sends[1:], strict=False):
    tracker.record_recv_time(now)
    if now > 10:
      slow |= not tracker.valid and "deviceState" not in ignore_avg_freq
      missing |= following - now >= 10 / 2.0
  return slow, missing


def test_stall():
  assert run(3.1, []) == (True, False)  # what happened on the road
  assert run(3.1, ["deviceState"]) == (False, False)
  assert run(6.0, ["deviceState"]) == (False, True)


def test_selfdrived_only_skips_the_average_rate():
  text = (ROOT / "selfdrive/selfdrived/selfdrived.py").read_text()
  assert "ignore_alive=ignore, ignore_avg_freq=ignore + ['deviceState']," in text
  assert "ignore_valid=ignore, " in text
