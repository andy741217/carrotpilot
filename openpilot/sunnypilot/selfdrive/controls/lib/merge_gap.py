"""EV6: the gap in the lane where we signal to, left or right, above all where a ramp joins the road: the car ahead there, the one behind, and
whether the room between them grows. It only tells. Out of the one list of all radars and the camera (allAround), with the lane and the trends of lane_gap.py.

It never says that the way is free. The corner radars had faster cars from up to 95 m on (2026-12-31). One that is 50 km/h faster needs seven seconds for
that, so "nobody seen" is all that can be said.
"""
import math

from openpilot.sunnypilot.selfdrive.controls.lib.lane_gap import LaneGap
from openpilot.sunnypilot.selfdrive.controls.lib.rear_guard import CARS, LANE, STANDING, WIDER, needed

NOBODY, SEEN, BESIDE, WAIT = 0, 1, 2, 3
MIN_SPEED = 40 / 3.6     # m/s
OFF_AFTER = 1.0          # s, the lamp blinks
ARRIVES = 8.0            # s in which the one behind is here: wait
FASTER = 1.0             # m/s, less is no faster
NEXT_TO = 2.0            # m between the bumpers, less is beside us
CAR = 4.2                # m, the length of the one behind
TREND = 0.8              # m/s by which the gap has to change
HOLD = 0.5               # s that a state stays, so that the words can be read


class Mirrored:
  """A vehicle as if the right side was the left one"""
  __slots__ = ("number", "x", "y", "ahead", "left", "accel", "sure")

  def __init__(self, k):
    self.number, self.x, self.y, self.ahead, self.left, self.accel, self.sure = k.number, k.x, -k.y, k.ahead, -k.left, k.accel, k.sure


class MergeGap:
  def __init__(self):
    self.lane, self.lit, self.right = LaneGap(), -math.inf, False
    self.front = math.nan, math.nan  # m to the one ahead there, and m/s that it is faster
    self.beside = math.nan           # m/s that one beside us is faster
    self.show = None
    self.state, self.since = NOBODY, -math.inf

  def update(self, vehicles, v_ego, steering_deg, blinker, alive, now, right=False):
    """right: we signal to the right. Sets show: None, or (state, m from our rear bumper to the one behind, m/s that it is faster, s until it is here,
    m of the gap, m/s by which it grows). What is not known is nan. alive: the corner radars report"""
    if blinker:
      self.lit = now
      if right != self.right:
        self.right, self.lane = right, LaneGap()
        self.state, self.since = NOBODY, -math.inf
    if now - self.lit > OFF_AFTER or v_ego < MIN_SPEED or not alive:
      self.show = None
      self.state, self.since = NOBODY, -math.inf
      self.lane.targets = {}
      self.front, self.beside = (math.nan, math.nan), math.nan
      return
    if self.right:
      vehicles, steering_deg = [Mirrored(k) for k in vehicles], -steering_deg
    self.lane.update(vehicles, v_ego, steering_deg, 0.0, now)
    ahead = behind = None
    beside = None
    for k in self.lane.targets.values():
      room = WIDER * max(-k.d, 0.0)
      if not k.sure or k.speed < STANDING or not LANE[0] - min(room, 0.8) < k.side < LANE[1] + room:
        continue
      back = -k.d - CARS  # m between its front and our rear bumper
      if k.d > NEXT_TO:
        ahead = k if ahead is None or k.d < ahead.d else ahead
      elif back < NEXT_TO:
        beside = k
      elif behind is None or k.d > behind.d:
        behind = k
    self.front = (ahead.d, ahead.v) if ahead is not None else (math.nan, math.nan)
    self.beside = beside.v if beside is not None else math.nan
    away = faster = arrives = gap = grows = math.nan
    if behind is not None:
      away, faster = -behind.d - CARS, behind.v
      if faster > FASTER:
        arrives = away / faster
      if ahead is not None:
        gap, grows = ahead.d - (behind.d + CAR), ahead.v - behind.v
    state = BESIDE if beside is not None else NOBODY if ahead is None and behind is None else SEEN
    if beside is None and behind is not None and (arrives < ARRIVES or away < needed(behind.v, v_ego)):
      state = WAIT
    if state >= self.state or now - self.since > HOLD:
      self.state = state
      self.since = now
    self.show = self.state, away, faster, arrives, gap, grows


def words(state, away, faster, arrives, gap, grows, metric=True, right=False):
  """Two lines for the phone"""
  side = "右" if right else "左"
  scale, unit = (3.6, "km/h") if metric else (2.2369363, "mph")
  if state == BESIDE:
    return [f"{side}邊有車", "先不要過去"]
  if state == WAIT and math.isfinite(away):
    first = f"{side}後 {away:.0f} m" + (f"，快 {faster * scale:.0f} {unit}" if faster > FASTER else "")
    return [first, f"約 {max(arrives, 1):.0f} 秒到，等它過" if math.isfinite(arrives) else "太近，先等"]
  if math.isfinite(gap):
    return [f"{side}側空檔 {gap:.0f} m", "正在變大" if grows > TREND else "正在縮小" if grows < -TREND else "大小不變"]
  if math.isfinite(away):
    return [f"{side}後 {away:.0f} m", "沒有靠近" if not faster > FASTER else f"快 {faster * scale:.0f} {unit}"]
  return [f"{side}後沒偵測到車", "遠處快車看不到，自己再確認"]
