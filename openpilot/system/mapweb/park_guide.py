"""Backs the EV6 into a space beside it, square to the lane: this turns the steering wheel, the driver does the pedals and the gear and looks around.

Everything is in the frame of the row: x along it, y towards it, the car starts at 0, 0 with heading 0, the rear axle is its place. A row to the right is
mirrored. In the end the front points away from the row, heading -90 degrees, and the front bumper is level with the neighbours.

One move ahead to swing the front out (D), then one back (R). The way back is the circle that touches the middle line of the space. That law keeps itself
right: wherever the driver stopped, the circle from there is the next one. Close to the line it follows the line. Before every move, and all the time in
reverse, the rest of the way is driven in advance with the same law and the real speed of the steering, to see how close the neighbours come.
"""
import json
import math
import os
import time

import numpy as np

WHEELBASE, STEER_RATIO, GAIN = 2.9, 16.0, 1.015  # the last from the car's own yaw sensor at full lock: 0.181 1/m at 441 degrees
MAX_ANGLE = 430.0  # deg. The car's own parking goes to 441
WHEEL_RATE = 90.0  # deg/s
FRONT, REAR, HALF = 3.77, 0.95, 0.96  # m of the car from the rear axle, half the width without the mirrors
MIRROR = 2.15, 1.07  # m ahead of the rear axle, and half the width over them
LINE, TURN = 0.5, 1.0  # 1/m: how hard it goes to the line, and into the direction for that
MARGIN, STOP_MARGIN = 0.12, 0.04  # m to the neighbours, to start a move and to stop it
OTHER_MARGIN = 0.5  # m to the other side of the lane
STEP = 0.1  # m of the drive in advance
MOST_AHEAD = 30  # times 0.2 m
SPEED = 0.55  # m/s that it expects
AHEAD_STEP = 2  # of STEP
STANDING = 0.03  # m/s


def curvature(angle: float) -> float:
  return GAIN * math.tan(math.radians(angle / STEER_RATIO)) / WHEELBASE


def wheel(bend: float) -> float:
  return min(max(math.degrees(math.atan(bend * WHEELBASE / GAIN)) * STEER_RATIO, -MAX_ANGLE), MAX_ANGLE)


MAX_BEND = curvature(MAX_ANGLE)


def outline():
  xs, ys = np.linspace(-REAR, FRONT, 20), np.linspace(-HALF, HALF, 9)
  sides = [np.stack((xs, np.full(20, s * HALF)), 1) for s in (1, -1)]
  ends = [np.stack((np.full(9, x), ys), 1) for x in (FRONT, -REAR)]
  return np.concatenate([*sides, *ends, [[MIRROR[0], MIRROR[1]], [MIRROR[0], -MIRROR[1]]]])


OUTLINE = outline()


class Space:
  def __init__(self, middle, face, width, other=7.0, neighbours=True):
    """middle: m ahead of our rear axle now, face: from the middle of our car to the row, other: to the other side of the lane"""
    self.middle, self.face, self.width, self.other, self.neighbours = middle, face, width, other, neighbours

  def room(self, poses) -> float:
    """The least distance to the neighbours and to the other side, less than 0 inside of them"""
    poses = np.asarray(poses, float).reshape(-1, 3)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    x = poses[:, 0][:, None] + OUTLINE[:, 0] * c - OUTLINE[:, 1] * s - self.middle
    y = poses[:, 1][:, None] + OUTLINE[:, 0] * s + OUTLINE[:, 1] * c
    other = (y + self.other).min() - OTHER_MARGIN + MARGIN
    if not self.neighbours:
      return float(other)
    side, front = self.width / 2 - np.abs(x), self.face - y  # both below 0: inside a neighbour
    near = np.where((side < 0) & (front < 0), np.maximum(side, front), np.where(front >= 0, np.where(side < 0, front, np.hypot(side, front)), side))
    return float(min(near.min(), other))

  @property
  def end(self) -> float:
    return self.face + FRONT


def back_bend(pose, space, rest=0.1) -> float:
  """The bend for the way back from here, positive is the steering wheel to the left. rest: how much is still turned while the wheel comes back"""
  x, _, h = pose
  turn, off = h + math.pi / 2, x - space.middle
  if turn > rest and math.cos(h) > 0.02:
    way = off / math.cos(h)  # straight back to the middle line
    bend = math.tan(turn / 2) / way if way > 0.05 else MAX_BEND
  else:
    bend = TURN * (turn - math.atan(LINE * off))
  return min(max(bend, -MAX_BEND), MAX_BEND)


def back_angle(pose, angle, speed, space) -> float:
  rest = max(curvature(abs(angle)) * max(speed, 0.15) * abs(angle) / WHEEL_RATE / 2, 0.1)
  return wheel(back_bend(pose, space, rest))


def move(pose, angle, step):
  """step in m, negative in reverse"""
  x, y, h = pose
  turned = h + curvature(angle) * step
  middle = (h + turned) / 2
  return x + math.cos(middle) * step, y + math.sin(middle) * step, turned


def way_back(pose, space, angle=None, speed=SPEED):
  """The rest of the way back as poses. Without an angle the wheel is turned before the car rolls"""
  poses, angle = [pose], wheel(back_bend(pose, space)) if angle is None else angle
  for _ in range(round(16 / STEP)):
    if poses[-1][1] >= space.end:
      break
    wanted, most = back_angle(poses[-1], angle, speed, space), WHEEL_RATE * STEP / speed
    angle += min(max(wanted - angle, -most), most)
    poses.append(move(poses[-1], angle, -STEP))
  return poses


def ends_well(poses, space) -> bool:
  x, y, h = poses[-1]
  return y >= space.end - STEP and abs(x - space.middle) < 0.12 and abs(h + math.pi / 2) < math.radians(3)


def plan(pose, space, spare=2):
  """spare: how many steps too far are still fine. (room, steering wheel, m ahead) of the best move ahead before the way back, None when there is none"""
  best = None
  for bend in (-1.0, -0.75, -0.5, -0.25, 0.0, 0.3, 0.6, 1.0):
    angle, poses = wheel(bend * MAX_BEND), [pose]
    rooms = []  # of the way back from each stop
    for n in range(MOST_AHEAD + 1 + spare):
      if n:
        for _ in range(AHEAD_STEP):
          poses.append(move(poses[-1], angle, STEP))
        if space.room(poses[-AHEAD_STEP:]) < MARGIN:
          break
      back = way_back(poses[-1], space)
      rooms.append(space.room(back[::2]) if ends_well(back, space) else -math.inf)
    for n in range(1, len(rooms) - spare):
      room, ahead = min(rooms[n:n + spare + 1]), n * AHEAD_STEP * STEP  # a little too far is fine too, and from too short it goes on ahead
      score = min(room, 0.35) - 0.015 * ahead
      if room >= MARGIN and (best is None or score > best[0]):
        best = score, room, angle, ahead
  return best[1:] if best else plan(pose, space, spare - 1) if spare else None


def good_stop(pose, angle, space, far=1.5):
  """m further ahead with the steering wheel like this, to where the way back has the most room, None when there is no such place"""
  best = None
  for n in range(round(far / STEP) + 1):
    back = way_back(pose, space)
    room = space.room(back[::2]) if ends_well(back, space) else -math.inf
    if room >= MARGIN and (best is None or room > best[0]):
      best = room, n * STEP
    pose = move(pose, angle, STEP)
  return best and best[1]


class ParkGuide:
  """Leads through one parking, asked for on the phone. So far only into a space that is not there, in an empty car park: in simulated parkings with
  the errors of the sensors the car ended within 13 cm nine times in ten, and about 20 cm off at worst. The space has only some 15 cm to spare on the
  way in, so this has to be seen with the real car before there is another one beside it"""
  HEARD = 3.0  # s without the phone
  RESULT = "/dev/shm/ev6_steer_result"  # car/park_steer.py says there why it let go
  BACK_OF_US, FACE, WIDTH = 1.15, 4.0, 2.7  # m: the driver sits level with the middle of the next space then
  TURNED = 8.0  # deg, near enough to roll
  MOVES = 3

  def __init__(self):
    self.id, self.heard, self.asked, self.off_until = 0, -math.inf, None, -math.inf
    self.stage, self.why, self.space, self.side = None, "", None, 1
    self.origin, self.angle, self.ahead, self.from_way, self.rolling, self.moves, self.result = (0.0, 0.0, 0.0), 0.0, 0.0, 0.0, False, 0, None
    self.checked, self.least, self.path, self.began = -math.inf, 9.0, [], 0.0
    self.now, self.stopping = 0.0, False

  def press(self, data) -> dict:
    now = time.monotonic()
    if "repeat" in data:
      if self.stage is not None and data["repeat"] == self.id:
        self.heard = now
        return {"id": self.id}
      return {"id": 0}
    if data["side"] not in ("left", "right", ""):
      raise ValueError("side")
    self.asked = data["side"]
    if data["side"]:
      self.id, self.heard = max(self.id + 1, int(now * 10) & 0x7FFFFFFF), now
      return {"id": self.id}
    return {"id": 0}

  def pose(self, here):
    dx, dy = here.x - self.origin[0], here.y - self.origin[1]
    c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
    return dx * c + dy * s, self.side * (dy * c - dx * s), self.side * (here.heading - self.origin[2])

  def end(self, why):
    self.stage, self.why, self.off_until = "end", why, self.now + 1.0

  def think(self, pose, here):
    """At a stop: back from here, or a move ahead first"""
    again = self.stage == "ahead"
    self.rolling, self.from_way, self.stopping = False, here.way, False
    if self.space.room(way_back(pose, self.space)[::2]) >= MARGIN and ends_well(way_back(pose, self.space), self.space):
      self.stage = "back"
      return
    more = good_stop(pose, self.angle, self.space) if again else None
    if more is not None:
      self.ahead = max(more, 0.2)
      return
    move_ahead = plan(pose, self.space) if self.moves < self.MOVES else None
    if move_ahead is None:
      self.end("這樣停不進去，開出來重新擺位置")
      return
    self.moves += 1
    _, self.angle, self.ahead = move_ahead
    self.stage = "ahead"

  def let_go(self) -> str | None:
    try:
      if os.path.getmtime(self.RESULT) < self.began:
        return None
      with open(self.RESULT) as f:
        result = json.load(f)
      return result["why"] if result.get("mode") == "park" else None
    except (OSError, ValueError, KeyError):
      return None

  def update(self, now, here, gear, wheel_now, speed, free) -> tuple[dict | None, dict | None]:
    """here: Spaces, gear: "D", "R" or another, speed in m/s without a sign, free: openpilot is not engaged. Returns (for the page, for card)"""
    self.now = now
    asked, self.asked = self.asked, None
    standing = speed < STANDING * 2
    if asked:
      self.side, self.origin, self.moves, self.result = 1 if asked == "left" else -1, (here.x, here.y, here.heading), 0, None
      self.space, self.began = Space(-self.BACK_OF_US, self.FACE, self.WIDTH), time.time()
      if not free or not standing:
        self.end("OP 要先關掉" if standing else "車子要先停住")
      else:
        self.think((0.0, 0.0, 0.0), here)
    elif asked == "" and self.stage is not None:
      if self.stage in ("end", "done"):
        self.stage = None
      else:
        self.end("停止了")
    if self.stage is None:
      return None, None
    running = self.stage not in ("end", "done")
    if running:
      why = None if now - self.heard < self.HEARD else "手機沒有回應"
      why = why or ("收不到車速" if here.t is None or now - here.t > 0.5 else "OP 啟動了" if not free else None) or self.let_go()
      if why:
        self.end(why)
        running = False
    pose = self.pose(here)
    steer, say, hint, go = None, "", "", None
    if self.stage == "ahead":
      go = self.ahead - (here.way - self.from_way)
      steer = self.angle
      if standing and self.stopping:
        self.think(pose, here)
        say, steer = "煞車踩住", None
      elif gear != "D":
        say, steer = "踩住煞車，掛 D", None
      elif not self.rolling and abs(self.side * wheel_now - self.angle) > self.TURNED and here.way - self.from_way < 0.1:
        say, hint = "煞車踩住", "方向盤在轉"
      else:
        self.rolling = True
        if go < 1.0 and now - self.checked > 0.2:
          self.checked = now
          more = good_stop(pose, self.angle, self.space)
          if more is not None:
            self.ahead, go = here.way - self.from_way + more, more
        self.stopping |= go < 0.05 + 0.4 * speed
        say = "停，踩煞車" if self.stopping else f"慢慢往前 {go:.1f} m"
    if self.stage == "back":
      start = wheel(back_bend(pose, self.space))
      go = self.space.end - pose[1]
      if gear != "R":
        say, self.rolling = "踩住煞車，掛 R", False
      elif not self.rolling and abs(self.side * wheel_now - start) > self.TURNED and standing:
        say, hint, steer = "煞車踩住", "方向盤在轉", start
      elif go < 0.25:
        say, steer = "停，踩煞車", 0.0
        if standing:
          self.stage = "done"
          self.result = round((pose[0] - self.space.middle) * 100), round(math.degrees(pose[2]) + 90)
      else:
        self.rolling = True
        steer = start if standing else back_angle(pose, self.side * wheel_now, speed, self.space)
        say, hint = "慢慢倒車" if speed < 0.8 else "太快了，慢一點", f"看後面，還有 {go:.1f} m"
        if now - self.checked > 0.25:
          self.checked = now
          rest = way_back(pose, self.space, self.side * wheel_now, max(speed, 0.3))
          self.least, self.path = self.space.room(rest[::2]), rest[::8]
        if self.least < STOP_MARGIN and not standing:
          say, hint = "停！踩煞車", "會擦到旁邊的格子"
        elif self.least < STOP_MARGIN:
          self.think(pose, here)
          say, hint = "煞車踩住", "換個角度再來"
    if self.stage == "done":
      off, turned = self.result
      say, steer = "停好了，掛 P", None
      hint = f"偏{'左' if off * self.side > 0 else '右'} {abs(off)} 公分，歪 {abs(turned)} 度"
    if self.stage == "end":
      say, hint, steer = "踩煞車", self.why, None
    shown = {"say": say, "hint": hint, "stage": self.stage, "id": self.id, "side": self.side, "picture": self.picture(pose)}
    if steer is not None:
      self.off_until = now + 1.0
      return shown, {"session": self.id, "stop": True, "steer": True, "angle": self.side * steer}
    return shown, {"session": self.id, "stop": True, "steer": False} if now < self.off_until else None

  def picture(self, pose):
    """Seen from the car: the space, and the way still to go back, in m to the left and ahead"""
    x, y, h = pose
    c, s = math.cos(h), math.sin(h)
    def seen(px, py):
      dx, dy = px - x, py - y
      return [round(self.side * (dy * c - dx * s), 2), round(dx * c + dy * s, 2)]
    m, half, face = self.space.middle, self.space.width / 2, self.space.face
    way = self.path if self.stage == "back" and self.rolling else []
    return {"space": [seen(m - half, face), seen(m - half, face + 5), seen(m + half, face + 5), seen(m + half, face)], "way": [seen(q[0], q[1]) for q in way]}
