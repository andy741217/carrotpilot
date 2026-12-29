#!/usr/bin/env python3
# ruff: noqa: B023  (in_gpu_wait runs within its own frame only)
from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, cast
import base64
import ctypes
from contextlib import nullcontext
import gc
from functools import cached_property
import os
os.environ['GMMU'] = '0' # for chestnut fast loading, noop for qcom
os.environ.setdefault('AM_POWER_LIMIT', '100')
os.environ.setdefault('AM_PERF_LEVEL', 'high')
from tinygrad.device import Buffer, Device
from tinygrad.dtype import DType, dtypes
from tinygrad.engine.jit import CapturedJit
from tinygrad.codegen.compile import lower_and_compile
from tinygrad.tensor import Tensor
from tinygrad.helpers import round_up
from tinygrad.uop.ops import UOp
if TYPE_CHECKING:
  from tinygrad.runtime.ops_amd import AMDDevice
import math
import pickle
import threading
import time
import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import cable_connected, usb_host_connected
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib import ev6_angle_servo
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, TurnDirection
from openpilot.selfdrive.navigation.route import next_turn, requested_turn
from openpilot.selfdrive.navigation.route_signal import RouteSignal
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, should_stop, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_driving_model_data, fill_pose_msg, PublishState
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.lane_assist import LaneAssist, Switch as LaneAssistSwitch
from openpilot.selfdrive.modeld.parallax.audio import AudioBuffer
from openpilot.selfdrive.modeld.parallax.live import (NavReader, lane_assist_step, parallax_begin, parallax_output, parallax_step, prepare_cabin, prepare_side,
                                                       prepare_side_view, replay_graph, start_cabin_process, start_side_process, use_cabin_process,
                                                       use_side_process)
from openpilot.selfdrive.modeld.parallax.reality.memory import ModelFeatures
from openpilot.selfdrive.modeld.parallax.vision.cache_clear import clear_caches_when_idle
from openpilot.selfdrive.modeld.parallax.vision.launch import addresses_in_one_piece, launch_path, one_launch
from openpilot.selfdrive.modeld.parallax.vision.side import SideStrips
from openpilot.selfdrive.modeld.parallax.vision.taps import STOCK, WIDTH
from openpilot.selfdrive.modeld.parallax.vision.window import SIZES as WINDOW_SIZES, cut, window_bytes, window_start, window_warp_path
from openpilot.selfdrive.modeld.helpers import MODELS_DIR, chestnut_present, chestnut_compiled, modeld_pkl_path, load_oob, wait_for_chestnut
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import CameraOffsetHelper
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.relc import RoadEdgeLaneChangeController

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3
BIG_MODEL_TIMEOUT = 60
NOT_FINITE_RETRIES = 1  # the frame is run again on the big model, about one frame late, before the fallback to the small model


def raw_curvature(model_output: dict[str, np.ndarray], lat_action_t: float, v_ego: float) -> float:
  """The steering that this model asks for by itself, before it is smoothed toward the command of the frame before"""
  if 'action' not in model_output:
    plan = model_output['plan'][0]
    return get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                   plan[:,Plan.ORIENTATION_RATE][:,2],
                                   ModelConstants.T_IDXS,
                                   v_ego,
                                   lat_action_t)
  return model_output['action'][0,0] / (max(2.5, v_ego))**2


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float) -> log.ModelDataV2.Action:
  if 'action' not in model_output:
    plan = model_output['plan'][0]
    desired_accel = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                        plan[:,Plan.ACCELERATION][:,0],
                                        ModelConstants.T_IDXS,
                                        action_t=long_action_t)
  else:
    desired_accel = model_output['action'][0,1]
  desired_curvature = raw_curvature(model_output, lat_action_t, v_ego)
  stop = should_stop(v_ego, desired_accel)
  desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
  if v_ego > MIN_LAT_CONTROL_SPEED:
    desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, LAT_SMOOTH_SECONDS)
  else:
    desired_curvature = prev_action.desiredCurvature

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                desiredAcceleration=float(desired_accel),
                                shouldStop=bool(stop))


class ChestnutGpuState:
  # GPU metrics require modeld's GPU context
  def __init__(self, pm: PubMaster, big: bool):
    self.pm = pm
    self.big = big
    self.valid = True
    self.sends = 0
    self.metrics = {}

  @cached_property
  def power_limit(self) -> int:
    smu = cast("AMDDevice", Device["AMD"]).iface.dev_impl.smu
    return smu._send_msg(smu.smu_mod.PPSMC_MSG_GetPptLimit, 0, read_back_arg=True, timeout=100)

  def send(self) -> None:
    msg = messaging.new_message('chestnutGpuState')
    state = msg.chestnutGpuState
    self.sends += 1
    if self.big and "AMD" in Device._opened_devices and self.sends % 100 == 1:
      try:
        smu = cast("AMDDevice", Device["AMD"]).iface.dev_impl.smu
        metrics_t = smu.smu_mod.SmuMetricsExternal_t
        smu._send_msg(smu.smu_mod.PPSMC_MSG_TransferTableSmu2Dram, smu.smu_mod.TABLE_SMU_METRICS, timeout=100)
        metrics_buf = bytearray(smu.adev.vram.view(smu.driver_table_paddr, ctypes.sizeof(metrics_t))[:])
        metrics = metrics_t.from_buffer(metrics_buf).SmuMetrics
        self.metrics = {'tempC': metrics.AvgTemperature[smu.smu_mod.TEMP_HOTSPOT],
                        'memoryTempC': metrics.AvgTemperature[smu.smu_mod.TEMP_MEM],
                        'powerDrawW': metrics.AverageSocketPower,
                        'powerLimitW': self.power_limit,
                        'gpuUsagePercent': metrics.AverageGfxActivity,
                        'gpuClockMhz': metrics.AverageGfxclkFrequencyPostDs,
                        'fanSpeedRpm': metrics.AvgFanRpm}
        self.valid = True
      except Exception:
        if self.valid:
          cloudlog.exception("chestnut state read failed")
        self.valid = False
        self.metrics.clear()
    if self.big:
      for k, v in self.metrics.items():
        setattr(state, k, v)

    msg.valid = not self.big or (self.valid and bool(self.metrics))
    self.pm.send('chestnutGpuState', msg)


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


def input_view(buffer: Buffer, shape: tuple[int, ...], dtype: DType, offset: int) -> Tensor:
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


def compile_copy(tensor: Tensor) -> Callable[[], Tensor]:
  fn, externs = Tensor.export(tensor)
  jit = CapturedJit(tensor, Tensor.compile(fn), externs, [], [], {})
  return lambda: jit([], {})


class ModelState(ModelStateBase):
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool, short_ways: bool = True):
    ModelStateBase.__init__(self)
    replay = replay_graph() if chestnut else None
    self.parallax_row = None
    jits, self.parallax_runner = replay if replay is not None else (load_oob(modeld_pkl_path(chestnut), chestnut), None)
    self.model_device = jits['input_specs']['new_img'][2]
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in jits['input_specs'].items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes if f'next_{name}' in jits['metadata']['output_shapes']}
    self.vision_input_names = ('img', 'big_img')
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.chestnut = chestnut

    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)
    self.cam = cam_w, cam_h, stride, y_height
    # the Chestnut gets only the part of the pictures that the warp reads (window.py), and the whole ones for a transform that does not fit
    self.run_window = None
    if short_ways and self.parallax_runner is not None and (window_path := window_warp_path(cam_w, cam_h)).is_file():
      try:
        with open(window_path, 'rb') as f:
          window = pickle.load(f)['run']
        window.captured._linear = lower_and_compile(window.captured._linear)
        self.run_window = window
      except Exception:
        cloudlog.exception("the window warp does not load")
    self.use_window, self.use_launch = self.run_window is not None, False
    self.whole_pictures = 0
    self.pack_inputs()
    with open(MODELS_DIR / f'{"big_" if chestnut else ""}driving_warp_{cam_w}x{cam_h}_tinygrad.pkl', 'rb') as f:
      self.run_warp = pickle.load(f)['run']
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    self.run_model = jits['run']
    self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}
    self.copy_outputs = compile_copy(self.outputs['outputs'].to('CPU'))
    if self.parallax_runner is not None:
      for run in (self.run_warp, self.run_model, self.run_window):
        try:
          if run is not None:
            run.captured._linear = clear_caches_when_idle(run.captured._linear)
        except Exception:  # it runs as before
          cloudlog.exception("the caches are cleared as the file says")
    # upload, warp and the big model as one launch, two of them: one for each order of the state buffers
    self.launch: Callable[[], None] | None = None  # in the order of the states now
    self.next_launch: Callable[[], None] | None = None
    if self.run_window is not None and (path := launch_path(cam_w, cam_h)).is_file():
      try:
        shape, dtype = self.input_shapes['new_img']
        image = Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
        buffers = {'upload': self.input_device, 'upload_host': self.input_host, 'new_img': image}
        buffers |= {name: self.input_queues[name] for name in self.state_pairs} | self.outputs
        self.launch, self.next_launch = one_launch(path, self.run_model, self.offsets, buffers, self.state_pairs)
        self.use_launch = True
      except Exception:
        cloudlog.exception("the one launch does not load")
    self.parser = Parser()

  def pack_inputs(self) -> None:
    # Pack host inputs into one upload to reduce USB transfer overhead for the eGPU.
    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    shapes = {'tfm': (2, 3, 3)} | {name: shape for name, (shape, _) in self.input_shapes.items()
                                   if name not in self.state_pairs and name != 'new_img'}
    if self.run_window is not None:
      shapes['start'] = (2, 2)
    npy_size = sum(round_up(math.prod(shape) * 4, 128) for shape in shapes.values())
    window_sizes = [window_bytes(size) for size in WINDOW_SIZES]
    self.packed_input = np.zeros(npy_size + (2 * self.frame_copy_size if self.run_window is None else sum(window_sizes)), dtype=np.uint8)
    self.input_host = Tensor(self.packed_input, device='NPY')
    self.input_device = self.input_host.to(self.model_device)
    self.copy_inputs = compile_copy(self.input_device)
    self.copy_inputs()
    self.npy = {}
    offset = 0
    self.offsets = {'input_frame': npy_size}
    for name, shape in shapes.items():
      self.offsets['M_inv' if name == 'tfm' else name] = offset
      self.npy[name] = np.ndarray(shape, dtype=np.int32 if name == 'start' else np.float32, buffer=self.packed_input, offset=offset)
      self.input_queues[name] = input_view(self.input_device._buffer(), shape, dtypes.int32 if name == 'start' else dtypes.float32, offset)
      offset += round_up(self.npy[name].nbytes, 128)
    tfm = self.input_queues.pop('tfm')
    if self.run_window is None:
      self.frames = self.packed_input[npy_size:].reshape(2, self.frame_copy_size)
      self.warp_inputs = {'input_frame': input_view(self.input_device._buffer(), self.frames.shape, dtypes.uint8, npy_size), 'M_inv': tfm}
      return
    self.windows = np.split(self.packed_input[npy_size:], window_sizes[:1])
    self.window_inputs = {'input_frame': input_view(self.input_device._buffer(), (sum(window_sizes),), dtypes.uint8, npy_size), 'M_inv': tfm,
                          'start': self.input_queues.pop('start')}
    self.frames = np.zeros((2, self.frame_copy_size), dtype=np.uint8)
    self.frames_host = Tensor(self.frames, device='NPY')
    self.frames_device = self.frames_host.to(self.model_device)
    self.copy_frames = compile_copy(self.frames_device)
    self.copy_frames()
    self.warp_inputs = {'input_frame': input_view(self.frames_device._buffer(), self.frames.shape, dtypes.uint8, 0), 'M_inv': tfm}

  def cut_windows(self, bufs: Mapping[str, VisionBuf | np.ndarray]) -> bool:
    """the windows of both pictures into the upload. False: the whole pictures go, a transform needs more than its window"""
    width, height, stride, y_height = self.cam
    starts = [window_start(tfm, size, width, height) for tfm, size in zip(self.npy['tfm'], WINDOW_SIZES, strict=True)]
    for i, (key, start, size) in enumerate(zip(self.vision_input_names, starts, WINDOW_SIZES, strict=True)):
      if start is None:
        return False
      self.npy['start'][i] = start
      cut(self.windows[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size), start, size, stride, y_height)
    return True

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    return {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

  def run(self, bufs: Mapping[str, VisionBuf | np.ndarray], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray]:
    for i, key in enumerate(self.vision_input_names):
      self.npy['tfm'][i] = transforms[key]
    window = self.use_window and self.cut_windows(bufs)
    if not window:
      if self.use_window:
        self.whole_pictures += 1
        if self.whole_pictures % 200 == 1:
          cloudlog.error(f"the warp needs more than its window, whole pictures sent: {self.whole_pictures}")
      for i, key in enumerate(self.vision_input_names):
        np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    self.npy['desire'][:] = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']

    for attempt in range(NOT_FINITE_RETRIES + 1):
      if window and self.use_launch and self.launch is not None:
        self.launch()
      else:
        self.copy_inputs()
        if window:
          self.input_queues['new_img'] = self.run_window(**self.window_inputs)
        else:
          if self.run_window is not None:
            self.copy_frames()
          self.input_queues['new_img'] = self.run_warp(**self.warp_inputs)
        self.run_model(output_buffers=self.outputs, **self.input_queues)
      if self.chestnut and (err := Device[cast(str, self.outputs['outputs'].device)].error_state.host.view(fmt='q')[0]):
        raise RuntimeError(f"chestnut failed with {err}")
      if after_enqueue is not None and attempt == 0:
        after_enqueue()
      model_output = self.copy_outputs().numpy()[0]
      if not self.chestnut or np.all(np.isfinite(model_output[:STOCK])):
        break
      # the queues are swapped only after a good run, so the next attempt starts from the same state
      cloudlog.error(f"big model output not finite, attempt {attempt + 1}")
    else:
      raise RuntimeError("model output not finite")
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    self.launch, self.next_launch = self.next_launch, self.launch
    return self._decode_output(model_output)

  def _decode_output(self, model_output: np.ndarray) -> dict[str, np.ndarray]:
    # the head reads the raw row, the parser changes its views in place
    self.parallax_row = model_output.copy() if self.parallax_runner is not None and model_output.shape == (WIDTH,) else None
    if self.parallax_runner is not None:
      model_output = model_output[:STOCK]
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))

    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    return outputs_dict

  def warmup(self) -> None:
    dummy_frames = {k: np.zeros(self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    eye = np.eye(3, dtype=np.float32)
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    with addresses_in_one_piece() if self.run_window is not None else nullcontext():
      if self.run_window is not None:
        self.check_short_ways(dims)
      self.run(dummy_frames, dict.fromkeys(self.vision_input_names, eye), {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
    if self.parallax_runner is not None:
      way = 'one launch' if self.use_launch else 'the window, launches apart' if self.use_window else 'whole pictures'
      cloudlog.warning(f"to the Chestnut: {way}")
    self.whole_pictures = 0
    self.packed_input[:] = 0
    self.reset_queues()

  def reset_queues(self) -> None:
    self.reset_parallax()
    for key in self.state_pairs:
      self.input_queues[key].assign(0).realize()
    self.prev_desire[:] = 0

  def reset_parallax(self) -> None:
    # the head's own memory only. Big keeps its recurrent state, like the drives the head was trained on
    self.parallax_row = None
    if self.parallax_runner is not None:
      self.parallax_runner.reset()

  def check_short_ways(self, dims: Mapping[str, int]) -> None:
    """Not upstream's: the files of the two short ways were made for upstream's tinygrad, here another one runs them. So before each drive the same
    made-up pictures go every way, from empty states: the one launch in both orders of the states, the whole pictures as always, and the window.
    A way that fails or gives any other number than the whole pictures is not used in this drive."""
    rng = np.random.default_rng(1)
    frames = {k: rng.integers(0, 256, self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    width, height, *_ = self.cam
    middle = np.array([[.9, .01, .35 * width], [-.01, .9, .35 * height], [0., 0., 1.]], dtype=np.float32)

    def answer(window: bool, launch: bool) -> list[np.ndarray] | None:
      self.use_window, self.use_launch, self.whole_pictures = window, launch, -1
      try:
        self.reset_queues()
        self.run(frames, dict.fromkeys(self.vision_input_names, middle), {k: np.full(v, .5, dtype=np.float32) for k, v in dims.items()})
        return [cast(np.ndarray, self.parallax_row), *(self.input_queues[name].numpy().copy() for name in self.state_pairs)]
      except Exception:
        cloudlog.exception(f"a way to the big model fails, window: {window}, one launch: {launch}")
        return None

    have_launch = self.launch is not None
    launches = [answer(True, True) for _ in range(2)] if have_launch else []  # each run changes the order of the states
    whole, window = answer(False, False), answer(True, False)

    def same(other: list[np.ndarray] | None) -> bool:
      return whole is not None and other is not None and all(np.array_equal(a, b, equal_nan=True) for a, b in zip(whole, other, strict=True))
    self.use_window = same(window)
    self.use_launch = self.use_window and have_launch and all(same(launch) for launch in launches)
    if not self.use_window or not self.use_launch:
      cloudlog.error(f"short ways to the big model that are not used: window {same(window)}, one launch {[same(launch) for launch in launches]}")


def main(demo=False):
  cloudlog.warning("modeld init")

  # a cable is a chestnut on its way, unless a USB host is on it
  CHESTNUT = chestnut_compiled() and (chestnut_present() or (cable_connected() and not usb_host_connected()))
  if CHESTNUT:
    from tinygrad.runtime.ops_amd import AMDDevice
    AMDDevice.wait_timeout_ms = 3000
  params = Params()
  params.put_bool("ChestnutLoading", CHESTNUT)
  params.remove("ChestnutActive")

  gc.disable()

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_NARROW_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_NARROW_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = None
  side_process = start_side_process() if CHESTNUT else None
  cabin_process = start_cabin_process() if CHESTNUT else None
  if CHESTNUT:
    big_model = None
    def load_big():
      nonlocal big_model
      try:
        wait_for_chestnut()
        m = ModelState(cam_w, cam_h, True, short_ways=not params.get_bool("ChestnutRetry"))  # after a failed load the way of before
        m.warmup()
        big_model = m
      except Exception:
        cloudlog.exception("big model load failed")
    loader = threading.Thread(target=load_big, daemon=True)
    loader.start()
    loader.join(BIG_MODEL_TIMEOUT)
    model = big_model
    if model is None and not params.get_bool("ChestnutRetry"):
      # a crank can cut the chestnut power during the load, retry once with an onroad cycle
      cloudlog.error("big model load failed, cycling onroad to retry")
      params.put_bool("ChestnutRetry", True)
      params.put_bool("OnroadCycleRequested", True)
    else:
      params.put_bool("ChestnutActive", model is not None)

  small_model = ModelState(cam_w, cam_h, False) if model is None or CHESTNUT else None
  if model is None:
    model = small_model
  assert model is not None
  use_side_process(model.parallax_runner, side_process)
  use_cabin_process(model.parallax_runner, cabin_process)
  params.put_bool("ChestnutLoading", False)
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pub_socks = ["modelV2", "drivingModelData", "cameraOdometry", "modelDataV2SP"] + (["chestnutGpuState"] if CHESTNUT else [])
  pm = PubMaster(pub_socks)
  sm = SubMaster(["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "lateralDelay", "navInstruction"], frequency=ModelConstants.MODEL_RUN_FREQ)

  publish_state = PublishState()
  params = Params()
  chestnut_state = ChestnutGpuState(pm, model.chestnut) if CHESTNUT else None

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  extrinsics_calibration_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()

  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  ev6_city_delay = ev6_angle_servo.read_city_delay(CP, params)
  ev6_turn_ahead = ev6_angle_servo.TurnAhead(CP, DT_MDL, params)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()
  route_signal = RouteSignal()
  RELC = RoadEdgeLaneChangeController()
  camera_offset = CameraOffsetHelper()

  side_strips = None  # side-view strips of the wide camera for the head
  lane_assist = LaneAssist()
  lane_switch = LaneAssistSwitch(params)
  lane_x = np.array(ModelConstants.X_IDXS)
  # the head for the speed only, Big steers. Read once: which model steers does not change on the road
  long_only = model.parallax_runner is not None and bool(params.get("ParallaxLongOnly", return_default=True))
  # for the picture of the street on the screen (parallax/reality), only when it is on: a copy of what Big sees, after the driving output is sent
  reality_features = ModelFeatures() if model.parallax_runner is not None and params.get_bool("RealityView") else None
  if reality_features is not None:
    reality_features.one_launch(model.use_launch)
  nav_reader = NavReader() if model.parallax_runner is not None else None
  # the head hears the last 1.6 s of the microphone; every message is kept, so the sockets are not conflated
  audio_sock = messaging.sub_sock('rawAudioData', conflate=False) if model.parallax_runner is not None else None
  alert_sock = messaging.sub_sock('selfdriveState', conflate=False) if model.parallax_runner is not None else None
  audio_buffer = AudioBuffer()

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                         extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    runner = model.parallax_runner
    # audio up to the moment the frame's car state is read, as in training
    audio_msgs, audio_t_read = None, time.monotonic_ns()
    if audio_sock is not None and alert_sock is not None:
      try:
        audio_msgs = (messaging.drain_sock(audio_sock), messaging.drain_sock(alert_sock))
      except Exception:
        pass
    desire = DH.desire
    if runner is not None and not long_only and desire in (log.Desire.turnLeft, log.Desire.turnRight):
      desire = log.Desire.none  # the head reads the blinkers and the route itself. As in its training, Big is asked for lane changes only
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["narrowRoadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    model.lat_delay = get_lat_delay(params, sm["lateralDelay"].lateralDelay)
    lat_delay = sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    if ev6_city_delay:  # as in controlsd
      lat_delay = ev6_angle_servo.city_delay(lat_delay, v_ego)
      lat_delay += ev6_turn_ahead.update(DH.lane_turn_direction != TurnDirection.none, v_ego)  # not in controlsd
    if sm.updated["extrinsicsCalibration"] and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]
      main_intrinsics = dc.wide_road.intrinsics if main_wide_camera else dc.narrow_road.intrinsics
      model_transform_main = get_warp_matrix(device_from_calib_euler, main_intrinsics, False).astype(np.float32)
      has_wide_camera = use_extra_client or main_wide_camera
      extra_intrinsics = dc.wide_road.intrinsics if has_wide_camera else dc.narrow_road.intrinsics
      model_transform_extra = get_warp_matrix(device_from_calib_euler, extra_intrinsics, True).astype(np.float32)
      extrinsics_calibration_seen = True
      camera_offset.load_offset(params)
      model_transform_main, model_transform_extra = camera_offset.update(model_transform_main, model_transform_extra, sm, main_wide_camera)
      if has_wide_camera and side_strips is None:
        side_strips = SideStrips(dc.wide_road.intrinsics)

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'traffic_convention': traffic_convention,
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
    }

    cameras_match = use_extra_client and abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) <= 10_000_000
    parallax_valid = False
    if runner is not None:
      runner.context.rhd = is_rhd
      runner.nav = nav_reader.update(sm, time.monotonic()) if nav_reader is not None else None
      runner.route_signal = nav_reader.signal if nav_reader is not None else None
      parallax_valid = (cameras_match and extrinsics_calibration_seen and sm.all_checks(['carState', 'controlsState'])
                        and math.isfinite(sm['controlsState'].curvature) and math.isfinite(sm['carState'].vEgo))
      try:
        if runner.context.discontinuous(meta_main.frame_id, meta_main.timestamp_eof):
          model.reset_parallax()
      except ValueError:
        model.reset_parallax()
        parallax_valid = False
    early = (False, None)

    mt1 = time.perf_counter()
    try:
      send_chestnut = (chestnut_state is not None and
                       run_count % round(ModelConstants.MODEL_RUN_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)

      def in_gpu_wait():
        # while the Chestnut runs Big: the side view, the microphone and the head's forecast. Only adding Big's row is left after it
        nonlocal early
        if chestnut_state is not None and send_chestnut:
          chestnut_state.send()
        if runner is None:
          return
        if side_strips is not None and cameras_match:
          if getattr(runner.side_net, 'takes_job', False):
            prepare_side_view(runner, meta_main.frame_id, meta_extra.frame_id, device_from_calib_euler, side_strips.intrinsics)
          else:
            prepare_side(runner, side_strips, device_from_calib_euler, buf_extra, meta_main.frame_id)
        if runner.cabin_net is not None and extrinsics_calibration_seen:
          prepare_cabin(runner, meta_main.frame_id, device_from_calib_euler, dc.cabin.focal_length)
        audio = None
        if audio_msgs is not None:
          try:
            audio = audio_buffer.step(audio_msgs[0], audio_msgs[1], audio_t_read, cloudlog.error)
          except Exception:
            pass
        if audio is None:
          audio_buffer.reset()
        early = parallax_begin(runner, meta_main.frame_id, meta_main.timestamp_eof, sm['carState'], sm['controlsState'].curvature, parallax_valid, audio)
      model_output = model.run(bufs, transforms, inputs, in_gpu_wait)
    except Exception:
      if not model.chestnut:
        raise
      # fallback to small model
      cloudlog.exception("big model failed, fall back to small")
      params.put_bool("ChestnutActive", False)
      assert small_model is not None
      model = small_model
      assert model is not None
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')
      mdv2sp_send = messaging.new_message('modelDataV2SP')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)
      prev_action = action
      fill_model_msg(modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, extrinsics_calibration_seen)
      modelv2_send.modelV2.big = model.chestnut
      if runner is not None and vipc_dropped_frames == 1:
        modelv2_send.valid = extrinsics_calibration_seen  # Big and the head are close to the frame budget, the head bridges one skipped frame

      parallax_drives = runner is not None and parallax_step(runner, modelv2_send.modelV2, model.parallax_row, parallax_valid and modelv2_send.valid, early)
      if parallax_drives:
        action = parallax_output(runner, modelv2_send.modelV2, action if long_only else None)
      if runner is not None:
        lane_change = DH.lane_change_state in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)
        assist_on = lane_switch.update(time.monotonic()) and not long_only  # it corrects the steering of the head only
        action = lane_assist_step(action, lane_assist, assist_on, parallax_drives and not long_only, model_output, v_ego, lane_x,
                                  sm['carState'].leftBlinker or sm['carState'].rightBlinker, lane_change, sm['carControl'].latActive)
        prev_action = action
        modelv2_send.modelV2.action = action

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      left_edge, right_edge = RELC.update_and_fill(modelv2_send.modelV2, mdv2sp_send.modelDataV2SP, v_ego)
      turn = next_turn(sm, time.monotonic())
      nav_turn = requested_turn(turn, v_ego, prev_action.shouldStop)
      own_signal = route_signal.update(turn, v_ego, time.monotonic())
      DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge, nav_turn, own_signal)
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      mdv2sp_send.valid = modelv2_send.valid
      mdv2sp_send.modelDataV2SP.laneTurnDirection = DH.lane_turn_direction
      if runner is not None:
        # for the log only (tools/ev6/diagnostic): what Big would steer while the head drives
        mdv2sp_send.modelDataV2SP.modelCurvature = float(raw_curvature(model_output, lat_action_t, v_ego))

      fill_driving_model_data(drivingdata_send, modelv2_send)
      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, extrinsics_calibration_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
      pm.send('modelDataV2SP', mdv2sp_send)
      if reality_features is not None:
        reality_features.write(model.parallax_row, meta_main.frame_id)
    last_vipc_frame_id = meta_main.frame_id

if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
