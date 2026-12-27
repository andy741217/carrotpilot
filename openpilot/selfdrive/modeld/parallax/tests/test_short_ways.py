"""modeld's ways to the big model: the whole pictures, the window of them, and one launch for all. A way that gives other numbers must not drive"""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.parallax.vision.launch import launch_path
from openpilot.selfdrive.modeld.parallax.vision.window import SIZES, window_bytes, window_start, window_warp_path

WIDTH, HEIGHT, STRIDE = 1344, 760, 1344
SIZE = STRIDE * HEIGHT * 3 // 2


class Held:
  """a buffer on the Chestnut"""
  def __init__(self, n=1):
    self.x = np.zeros(n)

  def assign(self, value):
    self.x[:] = value
    return self

  def realize(self):
    return self

  def numpy(self):
    return self.x


def big_model(monkeypatch, window_off=0., launch_off=(0., 0.), launch_fails=False, bad_runs=0):
  """a ModelState whose big model adds what it sees to its state. The offs: how wrong a way is"""
  state = modeld.ModelState.__new__(modeld.ModelState)
  state.chestnut, state.vision_input_names, state.frame_copy_size, state.cam = True, ('img', 'big_img'), SIZE, (WIDTH, HEIGHT, STRIDE, HEIGHT)
  state.npy = {'tfm': np.zeros((2, 3, 3), np.float32), 'start': np.zeros((2, 2), np.int32), 'desire': np.zeros(8), 'traffic_convention': np.zeros(2),
               'action_t': np.zeros(2)}
  state.prev_desire, state.packed_input, state.frames = np.zeros(8), np.zeros(8, np.uint8), np.zeros((2, SIZE), np.uint8)
  state.windows = [np.zeros(window_bytes(size), np.uint8) for size in SIZES]
  state.state_pairs, state.output_slices = {'state_q': 'next_state_q'}, {'plan': slice(0, 1)}
  now, after = Held(), Held()
  state.input_queues, state.outputs = {'state_q': now}, {'next_state_q': after, 'outputs': SimpleNamespace(device='chestnut')}
  state.warp_inputs, state.window_inputs, state.whole_pictures, runs = {}, {}, 0, []

  def seen(window):
    """one pixel that every way reads"""
    i, j = (380, 672)
    if not window:
      return float(state.frames[0].reshape(-1, STRIDE)[i, j])
    row, col = state.npy['start'][0]
    return float(state.windows[0].reshape(-1, SIZES[0][1])[i - row, j - col])

  def big(way, pixel, came, goes):
    runs.append((way, float(came.x[0])))
    goes.x[:] = came.x + pixel + 1

  def launch(came, goes, off):
    def go():
      if launch_fails:
        raise RuntimeError('it hangs')
      big('launch', seen(True) + off, came, goes)
    return go
  state.copy_inputs = state.copy_frames = lambda: None
  state.run_warp, state.run_window = (lambda: ('whole', seen(False))), (lambda: ('window', seen(True) + window_off))
  state.run_model = lambda output_buffers, state_q, new_img: big(*new_img, state_q, output_buffers['next_state_q'])
  state.launch, state.next_launch = launch(now, after, launch_off[0]), launch(after, now, launch_off[1])
  state.use_window = state.use_launch = True
  state.copy_outputs = lambda: SimpleNamespace(numpy=lambda: np.array([[np.nan if len(runs) <= bad_runs else state.outputs['next_state_q'].x[0]]]))
  state.parallax_runner = MagicMock()

  def decode(output):
    state.parallax_row = output.copy()
    return output
  state._decode_output = decode
  device = MagicMock()
  device.__getitem__.return_value.error_state.host.view.return_value = [0]
  monkeypatch.setattr(modeld, 'Device', device)
  errors = []
  for name in ('error', 'exception'):
    monkeypatch.setattr(modeld.cloudlog, name, errors.append)
  return state, runs, errors


def drive(state, tfm, n=1):
  frames = {k: np.full(SIZE, 7, np.uint8) for k in state.vision_input_names}
  for _ in range(n):
    state.run(frames, dict.fromkeys(state.vision_input_names, tfm), {'desire_pulse': np.zeros(8), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)})


FITS = np.array([[.9, 0, 440], [0, .9, 265], [0, 0, 1]], np.float32)


@pytest.mark.parametrize('wrong,ways', [
  ({}, 'launch'),
  ({'launch_off': (0., 1.)}, 'window'),
  ({'launch_off': (1., 0.)}, 'window'),
  ({'launch_fails': True}, 'window'),
  ({'window_off': 1.}, 'whole'),
  ({'window_off': 1., 'launch_off': (1., 1.)}, 'whole'),
])
def test_only_a_way_with_the_same_numbers_drives(monkeypatch, wrong, ways):
  state, runs, errors = big_model(monkeypatch, **wrong)
  state.warmup()
  assert state.input_queues['state_q'].x[0] == 0. and not state.prev_desire.any()
  assert bool(errors) == bool(wrong)
  runs.clear()
  drive(state, FITS, 3)
  assert runs == [(ways, 0.), (ways, 8.), (ways, 16.)]


def test_whole_pictures_between_launches(monkeypatch):
  # a transform that needs more than the window: from the states of the launch before, and the next launch from its states
  state, runs, _ = big_model(monkeypatch)
  state.warmup()
  runs.clear()
  drive(state, FITS)
  drive(state, np.diag([3., 3., 1.]).astype(np.float32))
  drive(state, FITS, 2)
  assert runs == [('launch', 0.), ('whole', 8.), ('launch', 16.), ('launch', 24.)]


def test_not_finite_runs_again_from_the_same_states(monkeypatch):
  state, runs, errors = big_model(monkeypatch, bad_runs=1)
  drive(state, FITS, 2)
  assert runs == [('launch', 0.), ('launch', 0.), ('launch', 8.)] and len(errors) == 1


def test_the_check_reads_from_the_window():
  # the made-up transform of check_short_ways fits both windows, else it would compare the whole pictures with themselves
  middle = np.array([[.9, .01, .35 * WIDTH], [-.01, .9, .35 * HEIGHT], [0., 0., 1.]], dtype=np.float32)
  assert all(window_start(middle, size, WIDTH, HEIGHT) is not None for size in SIZES)


def test_files_are_there():
  # the C4's cameras. In Git itself, not in LFS
  for path in (launch_path(WIDTH, HEIGHT), window_warp_path(WIDTH, HEIGHT)):
    assert path.read_bytes()[:1] == b'\x80'
