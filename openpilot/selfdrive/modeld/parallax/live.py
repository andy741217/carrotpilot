"""The Parallax head in modeld: what commaai/openpilot parallax (305ed9cd) does in its modeld.py, for the V4 head on Big. Left out: the
fits to human driving, the view of the whole driver camera, the Reality View, the shorter upload and the one launch on the Chestnut (their compiled
files belong to upstream's tinygrad, ours is another one), and the second thread of modeld (Ahead). That one only saves time, and it is realtime on
core 6 above every other process there: upstream has selfdrived on core 4, here it runs on core 6."""
import math
import time
from pathlib import Path

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from opendbc.car.structs import car
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.fill_model_msg import fill_xyzt
from openpilot.selfdrive.modeld.helpers import load_oob
from openpilot.selfdrive.modeld.parallax import download
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.parallax.mapinput import FEATURE as NAV_FEATURE
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.vision.sidenet import CabinProcess, SideProcess, cabin_job, has_cabin, has_net, side_job
from openpilot.selfdrive.modeld.parallax.vision.taps import CHECKPOINT, SCHEMA, WIDTH
from openpilot.selfdrive.navigation.route import TURN, next_turn
from openpilot.selfdrive.navigation.route_signal import RouteSignal

# up to this many skipped or invalid frames in a row are bridged, more restarts the 1.5 s warm-up
PARALLAX_MAX_BRIDGE = 2
PARALLAX_LOG_TIME = [-1e9]
NAV_STALE_S = .5  # a map input for a time farther away than this is not used
SIDE_LOG_TIME = [-1e9]
CABIN_LOG_TIME = [-1e9]
SIDE_CUT_LIMIT = .015  # s, Big takes ~36 ms. On a comma four the cut takes 2.1 ms and the encode 4.4 ms (p99)


def replay_graph():
  """(Big with the outputs that the head reads, the head), None = drive with the stock Big model"""
  if not (Params().get_bool("ParallaxModel") and download.ready()):
    return None
  try:
    if download.sha256(download.MODEL) != download.SHA256:
      raise ValueError('Unrecognized Parallax replay graph')
    jits = load_oob(Path(download.MODEL), True)
    metadata = jits['metadata']['metadata']
    if (metadata['model_checkpoint'] != CHECKPOINT or metadata['parallax_schema'] != SCHEMA or
        tuple(jits['output_specs']['outputs'][0]) != (1, WIDTH)):
      raise ValueError('Incompatible Parallax replay graph')
    runner = ParallaxRunner(context=V4Context(max_bridge=PARALLAX_MAX_BRIDGE), heads=V4Head())
    cloudlog.warning(f"Parallax: head {runner.heads.name}")
    return jits, runner
  except Exception:
    cloudlog.exception('Parallax unavailable, using the stock Big model')
    return None


def start_side_process():
  """The net of the side view on the comma's own GPU, in a process of its own, None without the head. It makes its graph (17 s) while Big
  loads, so it starts before that."""
  if not (Params().get_bool("ParallaxModel") and download.ready() and has_net()):
    return None
  try:
    return SideProcess()
  except Exception:
    cloudlog.exception('Parallax side net did not start')
    return None


def start_cabin_process():
  """The same for the net on the car's windows in the driver camera. The process reads the camera itself"""
  if not (Params().get_bool("ParallaxModel") and download.ready() and has_cabin()):
    return None
  try:
    return CabinProcess()
  except Exception:
    cloudlog.exception('Parallax driver camera net did not start')
    return None


def use_side_process(runner, process):
  """After the models are loaded: the head reads the process, or it ends when no head runs. Without a process its net runs in modeld"""
  if process is None:
    return
  if runner is not None:
    runner.side_net = process
  else:
    process.close()


def use_cabin_process(runner, process):
  """The same for the driver camera's windows. Without a process the head runs without that camera"""
  if process is None:
    return
  if runner is not None:
    runner.cabin_net = process
  else:
    process.close()


def signed_speed(car_state):
  """m/s, negative in reverse as in training: the distance history counts it back. The EV6 gives a positive speed in reverse"""
  return -abs(car_state.vEgo) if car_state.gearShifter == car.CarState.GearShifter.reverse else max(0., car_state.vEgo)


def prepare_side(runner, strips, rpy, buf, frame_id):
  """Cut the wide camera's side strips and encode them. After a failure or a slow cut, v3 runs this frame without them."""
  start = time.monotonic()
  try:
    strips.calibrate(rpy)
    luma = np.frombuffer(buf.data, dtype=np.uint8, count=buf.stride * buf.height).reshape(buf.height, buf.stride)
    cut = strips.extract(luma[:, :buf.width], runner.side_wide)
    cut, wide = cut if runner.side_wide else (cut, None)
    runner.prepare_side(frame_id, cut, wide=wide, encode=time.monotonic() - start < SIDE_CUT_LIMIT)
  except Exception:
    # a traceback every frame slows modeld down, log at most every 10 s
    if start - SIDE_LOG_TIME[0] > 10.:
      SIDE_LOG_TIME[0] = start
      cloudlog.exception('Parallax side strips failed')


def prepare_side_view(runner, *job):
  """The side view of a net with a process of its own: the process reads the wide camera. job: as sidenet.side_job"""
  try:
    runner.prepare_side_view(job[0], side_job(*job))
  except Exception:
    if time.monotonic() - SIDE_LOG_TIME[0] > 10.:
      SIDE_LOG_TIME[0] = time.monotonic()
      cloudlog.exception('Parallax side view failed')


def prepare_cabin(runner, frame_id, rpy, focal):
  """The driver camera's windows: their process reads the camera. After a failure the head runs without them."""
  try:
    runner.prepare_cabin(frame_id, cabin_job(frame_id, rpy, focal))
  except Exception:
    now = time.monotonic()
    if now - CABIN_LOG_TIME[0] > 10.:
      CABIN_LOG_TIME[0] = now
      cloudlog.exception('Parallax driver camera windows failed')


class NavReader:
  """The newest map input from mapsd, None = no map. The head gets it only while a route is followed whose mode on the phone page is
  the one that also turns: in the other modes the driver did not ask the model to follow it."""
  def __init__(self):
    self.sock = messaging.sub_sock('navModelInput', conflate=True)
    self.feature, self.target_t = None, -math.inf
    self.route_signal, self.signal = RouteSignal(), None

  def update(self, sm, t):
    try:
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.feature = np.array(msg.navModelInput.feature, dtype=np.float32) if msg.valid else None
        self.target_t = msg.navModelInput.targetMonoTime * 1e-9
      turn = next_turn(sm, t)
    except Exception:
      self.feature = turn = None
      parallax_log_failure()
    usable = (turn is not None and turn[3] == TURN and abs(t - self.target_t) < NAV_STALE_S and self.feature is not None and
              self.feature.shape == (NAV_FEATURE,) and np.isfinite(self.feature).all())
    self.signal = self.route_signal.update(turn if usable else None, sm['carState'].vEgo, t)
    return self.feature if usable else None


def lamps(runner, car_state):
  """(left, right) for the head: the driver's, else our own for the turn of the route that the head sees. It turns with more
  determination with the signal on. Lane changes stay with the driver's"""
  if car_state.leftBlinker or car_state.rightBlinker:
    return car_state.leftBlinker, car_state.rightBlinker
  signal = getattr(runner, 'route_signal', None)
  return signal == 'left', signal == 'right'


def parallax_log_failure():
  # a traceback every frame slows modeld down, log at most every 10 s
  now = time.monotonic()
  if now - PARALLAX_LOG_TIME[0] > 10.:
    PARALLAX_LOG_TIME[0] = now
    cloudlog.exception('Parallax replay frame rejected')


def parallax_begin(runner, frame_id, timestamp_eof, car_state, curvature, valid, audio=None):
  """For a head that reads no output of this frame's Big run (V4): its forecast during the Big wait. Returns
  (begun, forecast); parallax_step then adds the Big row (finish) or marks the frame missing."""
  speed = signed_speed(car_state)
  if not (valid and math.isfinite(speed) and math.isfinite(curvature)):
    return False, None
  try:
    runner.set_blindspot(car_state.leftBlindspot, car_state.rightBlindspot)
    return True, runner.begin(frame_id, timestamp_eof, speed, curvature, *lamps(runner, car_state), audio=audio)
  except Exception:
    runner.reset()
    parallax_log_failure()
    return False, None


def parallax_step(runner, model_v2, row, valid, early):
  """Adds this frame's Big row to the head's context. early: parallax_begin's (begun, forecast). True while the head drives: a new command,
  or its last one held through a short skip."""
  # every frame tells which head runs, so a log shows it
  model_v2.parallaxHead = runner.heads.name
  result = None
  begun, forecast = early
  if begun:
    try:
      if valid and row is not None:
        runner.finish_later(row)  # added at the start of the next frame, while the GPU runs Big
        result = forecast
      else:
        # no Big row for this frame: it is held as a skipped frame and its forecast is not used
        runner.finish_missing()
    except Exception:
      runner.reset()
      parallax_log_failure()
  if result is not None:
    runner.last_action, runner.last_plan, runner.held = result.as_action(), result.ui_plan(), 0
  elif runner.last_action is not None and runner.held < PARALLAX_MAX_BRIDGE:
    # hold the last command through a short skip, switching to Big's for one frame jerks the wheel
    runner.held += 1
  else:
    runner.last_action = runner.last_plan = None
  model_v2.parallaxNav = runner.last_action is not None and runner.nav is not None
  return runner.last_action is not None


def fill_plan(model_v2, plan):
  """modelV2's path, speed and yaw rate from the head's own plan (Forecast.ui_plan), so everything that reads them, curve speed, leads in
  turns, the accel boost and the maps, follows the path that is driven and not the one of Big"""
  t, x, y, speed, accel, heading = np.asarray(plan, np.float64).T
  # the plan starts at the car: t = 0 with the first speed and accel
  t, x, y, heading = np.r_[0., t], np.r_[0., x], np.r_[0., y], np.r_[0., heading]
  speed, accel = np.r_[speed[0], speed], np.r_[accel[0], accel]
  ts = np.asarray(ModelConstants.T_IDXS, np.float64)
  times, zero = ts.tolist(), np.zeros(len(ts), np.float32)
  psi = np.radians(np.interp(ts, t, heading))
  height = np.array(model_v2.position.z, np.float32)  # the head has none, Big's keeps the drawn path on the road
  fill_xyzt(model_v2.position, times, np.interp(ts, t, x), np.interp(ts, t, y), height if len(height) == len(ts) else zero, zero, zero, zero)
  fill_xyzt(model_v2.velocity, times, np.interp(ts, t, speed), zero, zero)
  fill_xyzt(model_v2.acceleration, times, np.interp(ts, t, accel), zero, zero)
  fill_xyzt(model_v2.orientation, times, zero, zero, psi)
  fill_xyzt(model_v2.orientationRate, times, zero, zero, np.gradient(psi, ts))


def parallax_output(runner, model_v2, steering=None):
  """The head's command. Call it only while the head drives. steering: the action of Big, when the driver wants the head for the speed only.
  Then the steering and the path in modelV2, which shows where the car goes, stay those of Big."""
  if steering is not None:
    action = log.ModelDataV2.Action(**runner.last_action)
    action.desiredCurvature = steering.desiredCurvature
    return action
  if runner.last_plan is not None:
    fill_plan(model_v2, runner.last_plan)
  return log.ModelDataV2.Action(**runner.last_action)


def lane_assist_step(action, assist, switch_on, drives, model_output, v_ego, lane_x, blinker, lane_change, lat_active):
  """The head's command plus the lane centering correction toward the ego lane lines of the model that ran on the comma (Big on V4,
  the stock small model under own vision), while the driver's switch is on. The same for every head the selector picks."""
  action.headCurvature = action.desiredCurvature
  action.laneAssistOn = switch_on
  if drives:
    lane_y, lane_probs = model_output['lane_lines'][0, 1:3, :, 0], model_output['lane_lines_prob'][0, 1::2][1:3]
    action.desiredCurvature = float(action.desiredCurvature + assist.update(
      v_ego, lane_x, lane_y[0], lane_y[1], lane_probs[0], lane_probs[1], blinker, lane_change, lat_active and switch_on))
  else:
    assist.reset()
  return action
