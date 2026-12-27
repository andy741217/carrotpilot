from unittest.mock import patch

from openpilot.selfdrive.ui.mici.onroad import navigation


def test_distance():
  for metric, meters, text in ((True, 994, '990 m'), (True, 1000, '1.0 km'), (True, 99940, '99.9 km'), (True, 99960, '100 km'), (True, 440300, '440 km'),
                               (False, 100, '350 ft'), (False, 1609.344, '1.0 mi'), (False, 200000, '124 mi')):
    with patch.object(navigation.ui_state, 'is_metric', metric):
      assert navigation.format_distance(meters) == text


def test_time_left():
  with patch.object(navigation.ui_state, 'is_metric', True):
    for seconds, meters, letters, text in ((720, 8500, 15, '12 min / 8.5 km'), (720, 8500, 12, '12 min'), (15900, 440300, 12, '4 h 25 min'),
                                           (10, 0, 12, '1 min / 0 m')):
      assert navigation.format_left(seconds, meters, lambda t, letters=letters: len(t) <= letters) == text
