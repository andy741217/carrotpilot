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


def back_angle(pose, angle, speed, space, rate=WHEEL_RATE) -> float:
  rest = max(curvature(abs(angle)) * max(speed, 0.15) * abs(angle) / rate / 2, 0.1)
  return wheel(back_bend(pose, space, rest))


def move(pose, angle, step):
  """step in m, negative in reverse"""
  x, y, h = pose
  turned = h + curvature(angle) * step
  middle = (h + turned) / 2
  return x + math.cos(middle) * step, y + math.sin(middle) * step, turned


def way_back(pose, space, angle=None, speed=SPEED, rate=WHEEL_RATE):
  """The rest of the way back as poses. Without an angle the wheel is turned before the car rolls"""
  poses, angle = [pose], wheel(back_bend(pose, space)) if angle is None else angle
  for _ in range(round(24 / STEP)):
    if poses[-1][1] >= space.end:
      break
    wanted, most = back_angle(poses[-1], angle, speed, space, rate), rate * STEP / speed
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


def straight_back(pose, space, far=9.0):
  """m straight back before the way back turns in, where that leaves the most room. None when there is no such place, 0 from right here"""
  best, straight = None, [pose]
  for n in range(round(far / 0.2) + 1):
    back = way_back(pose, space, 0.0 if n else None)  # the wheel turns while the car rolls then
    room = min(space.room(back[::2]), space.room(straight)) if ends_well(back, space) else -math.inf
    score = min(room, 0.35) - 0.005 * n
    if room >= MARGIN and (best is None or score > best[0]):
      best = score, n * 0.2
    pose = move(pose, 0.0, -0.2)
    straight.append(pose)
  return best and best[1]


class ParkGuide:
  """Leads through one parking, asked for on the phone. So far only into a space that is not there, in an empty car park: in simulated parkings with
  the errors of the sensors the car ended within 13 cm nine times in ten, and about 20 cm off at worst. The space has only some 15 cm to spare on the
  way in, so this has to be seen with the real car before there is another one beside it"""
  HEARD = 3.0  # s without the phone
  RESULT, STATE = "/dev/shm/ev6_steer_result", "/dev/shm/ev6_steer_state"  # car/park_steer.py says there why it let go, and whether it holds the wheel
  BACK_OF_US, FACE, WIDTH = 1.15, 4.0, 2.7  # m: the driver sits level with the middle of the next space then
  TURNED = 8.0  # deg, near enough to roll
  STRAIGHT = 12.0  # deg: the steering only takes hold of the wheel here (car/park_steer.py, GRAB)
  STALE, STALE_KEPT, STALE_RUNNING = 0.5, 10.0, 2.5  # s without the speed: it waits, and how long until that is the end
  NEAR_BY_HAND, FAR_BY_HAND = 20.0, 120.0  # deg from the angle that is right: near enough to roll, and too far to go on
  LAG, CAUGHT_UP = 60.0, 10.0  # deg that the wheel is behind on the way back. Where that ends crooked, the car waits once until it is there
  CROOKED = 0.3, math.radians(6)  # m beside the middle, and turned
  FAST, SLOW = 0.8, 0.5  # m/s: too fast from the first on, until below the second
  SLOWEST = 25.0  # deg/s: the wheel turns slower than WHEEL_RATE when that is hard work, how fast is measured
  MOVES = 3
  FAR = 60.0  # m: what the wheels and the yaw sensor tell drifts, then the kept place is not good enough any more

  def __init__(self, log=None):
    self.id, self.heard, self.asked, self.off_until = 0, -math.inf, None, -math.inf
    self.stage, self.why, self.space, self.side = None, "", None, 1
    self.origin, self.angle, self.ahead, self.from_way, self.rolling, self.moves, self.result = (0.0, 0.0, 0.0), 0.0, 0.0, 0.0, False, 0, None
    self.checked, self.least, self.path, self.began = -math.inf, 9.0, [], 0.0
    self.now, self.stopping = 0.0, False
    self.better, self.silent, self.lost = None, None, 0
    self.log, self.noted = log, None
    # the angle it holds, whether the steering let go, how often, the number for card, when card said so
    self.last, self.loose, self.let, self.session, self.read = None, False, 0, 0, None
    self.by_hand = self.halt = self.catching = self.stopped = self.crooked = self.fast = False
    self.rate, self.wheel_was = WHEEL_RATE, None
    self.kept, self.ready, self.straight = None, False, 0.0  # where the car stood (x, y, heading, way), whether it gets there from here, m

  def press(self, data) -> dict:
    now = time.monotonic()
    if "repeat" in data:
      if self.stage is not None and data["repeat"] == self.id:
        self.heard = now
        return {"id": self.id}
      return {"id": 0}
    if data["side"] not in ("left", "right", "keep", "again", ""):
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
    self.catching = self.stopped = self.crooked = self.fast = False
    self.straight = straight_back(pose, self.space)
    if self.straight is not None:
      self.stage = "back"
      return
    self.straight = 0.0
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

  def face_it(self, here):
    """The row is square to the car that stood in the space, and we look along it by now, one way or the other"""
    x, y, heading = self.kept[:3]
    self.side = 1 if math.sin(here.heading - heading) > 0 else -1
    self.origin = here.x, here.y, heading + self.side * math.pi / 2
    dx, dy = x - here.x, y - here.y
    c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
    self.space = Space(dx * c + dy * s, self.side * (dy * c - dx * s) - FRONT, self.WIDTH)

  def wait(self, here, gear, standing, wheel_now):
    """Shows where the kept space is, while the driver drives out"""
    self.stage = "kept"
    far = here.way - self.kept[3]
    stale = self.stale(here)
    if 0.0 < stale <= self.STALE_KEPT and here.lost == self.kept[4]:
      self.ready = False
      self.face_it(here)
      return self.show("等一下", "在等車速，車子先不要動", self.pose(here)), None
    if here.lost != self.kept[4]:
      self.kept = None
      self.end("中間漏了車速，停回格子再記一次")
      return self.show("踩煞車", self.why, (0.0, 0.0, 0.0)), None
    if far > self.FAR or stale:
      self.kept = None
      self.end("開太遠了，位置不準。停回格子再記一次" if far > self.FAR else "收不到車速")
      return self.show("踩煞車", self.why, (0.0, 0.0, 0.0)), None
    self.face_it(here)
    pose = self.pose(here)
    turned = abs(pose[2])
    if now_ready := standing and turned < math.radians(25) and self.space.face > 2.5:
      if self.now - self.checked > 0.5:
        self.checked = self.now
        self.ready = straight_back(pose, self.space) is not None or plan(pose, self.space) is not None
        self.better = None if self.ready else next((d for d in (1, -1, 2, -2, 3, -3, 4, 5, 6)
                                                    if straight_back(move(pose, 0.0, d), self.space, 1.0) is not None), None)
    self.ready = self.ready and now_ready and abs(wheel_now) < self.STRAIGHT
    if now_ready and abs(wheel_now) >= self.STRAIGHT:
      say, hint = "方向盤先回正", "讓車子慢慢滾一點再轉，比較輕"
    elif self.ready:
      say, hint = "可以了，踩住煞車", "按「倒回方框」"
    elif far < 3.0:
      say, hint = "方框記住了", "直直往前開出去約 3 m，再轉進走道"
    elif turned > math.radians(25):
      say, hint = "轉進走道", "左轉右轉都可以，轉到跟格線垂直"
    elif standing:
      say = "這裡倒不進去"
      hint = "離格子太近或太歪，往走道外面移一點" if self.better is None else \
             f"直直{'往前' if self.better > 0 else '後退'}約 {abs(self.better)} m 再停"
    else:
      say, hint = "停，踩住煞車", "看這裡倒不倒得進去"
    return self.show(say, hint, pose), None

  def show(self, say, hint, pose):
    return {"say": say, "hint": hint, "stage": self.stage, "id": self.id, "side": self.side, "ready": self.ready and self.stage == "kept",
            "picture": self.picture(pose)}

  def stale(self, here) -> float:
    """For how long there is no speed, s, 0 when there is"""
    if here.t is not None and self.now - here.t <= self.STALE:
      self.silent = None
      return 0.0
    self.silent = self.now if self.silent is None else self.silent
    return max(self.now - self.silent, 1e-3)

  def steady(self) -> bool:
    """Whether the steering holds the wheel for this order, True where nobody says so"""
    try:
      with open(self.STATE) as f:
        state = json.load(f)
      return state["session"] == self.session and state["steady"]
    except (OSError, ValueError, KeyError, TypeError):
      return True

  def measure(self, now, wheel_now):
    """How fast the steering turns the wheel while it has far to go. Hard work is slow, and then the wheel has to come back earlier"""
    was, self.wheel_was = self.wheel_was, (now, wheel_now)
    if was is None or self.by_hand or self.last is None or not 0.01 < now - was[0] < 0.3:
      return
    if abs(self.side * self.last - wheel_now) > 40.0 and (self.side * self.last - wheel_now) * (wheel_now - was[1]) > 0:
      self.rate += (min(max(abs(wheel_now - was[1]) / (now - was[0]), self.SLOWEST), WHEEL_RATE) - self.rate) * 0.1

  def let_go(self) -> str | None:
    try:
      written = os.path.getmtime(self.RESULT)
      if written < self.began or written == self.read:
        return None
      with open(self.RESULT) as f:
        result = json.load(f)
      if result.get("mode") == "park" and result.get("loose"):
        self.loose, self.read = True, written
        self.let += 1
        return None
      return result["why"] if result.get("mode") == "park" else None
    except (OSError, ValueError, KeyError):
      return None

  def update(self, now, here, gear, wheel_now, speed, free) -> tuple[dict | None, dict | None]:
    shown, order = self.lead(now, here, gear, wheel_now, speed, free)
    self.note(shown, gear, wheel_now, speed)
    return shown, order

  def note(self, shown, gear, wheel_now, speed):
    """Every new order for the log, without the numbers in it, so that it can be seen later what made the driver stop"""
    told = shown and (shown["stage"], shown["say"].split(" ")[0], shown["hint"] if shown["stage"] in ("end", "done") else "")
    if told == self.noted:
      return
    self.noted = told
    if shown is not None and self.log is not None:
      self.log(f"park guide: {shown['stage']} {shown['say']} / {shown['hint']} ({gear or '-'} {speed * 3.6:.1f} km/h, wheel {wheel_now:.0f}, "
               f"{'by hand' if self.by_hand else 'steers' if self.last is not None else 'free'}, phone {self.now - self.heard:.1f} s)")

  def lead(self, now, here, gear, wheel_now, speed, free) -> tuple[dict | None, dict | None]:
    """here: Spaces, gear: "D", "R" or another, speed in m/s without a sign, free: openpilot is not engaged. Returns (for the page, for card)"""
    self.now = now
    asked, self.asked = self.asked, None
    standing = speed < STANDING * 2
    if asked == "keep":
      self.kept, self.ready, self.checked = (here.x, here.y, here.heading, here.way, here.lost), False, -math.inf
      if not standing:
        self.kept, self.stage = None, None
      else:
        self.stage = "kept"
    elif asked == "again":
      if self.kept is not None and self.stage == "kept" and self.ready and free and standing:
        self.face_it(here)
        self.moves, self.result, self.began, self.ready = 0, None, time.time(), False
        self.think(self.pose(here), here)
    elif asked:
      self.kept = None
      self.side, self.origin, self.moves, self.result = 1 if asked == "left" else -1, (here.x, here.y, here.heading), 0, None
      self.space, self.began = Space(-self.BACK_OF_US, self.FACE, self.WIDTH), time.time()
      if not free or not standing:
        self.end("OP 要先關掉" if standing else "車子要先停住")
      else:
        self.think((0.0, 0.0, 0.0), here)
    elif asked == "" and self.stage is not None:
      if self.stage == "kept":
        self.stage = self.kept = None
      elif self.stage in ("end", "done"):
        self.stage = "kept" if self.kept is not None else None
      else:
        self.end("停止了")
    if asked:
      self.last, self.loose, self.let, self.session, self.lost = None, False, 0, self.id, here.lost
      self.by_hand = self.halt = self.catching = self.stopped = False
      self.rate, self.wheel_was = WHEEL_RATE, None
    if self.stage is None:
      return None, None
    if self.stage == "kept":
      return self.wait(here, gear, standing, wheel_now)
    running = self.stage not in ("end", "done")
    if running:
      why = None if now - self.heard < self.HEARD else "手機沒有回應"
      stale = self.stale(here)
      why = why or ("收不到車速" if stale > self.STALE_RUNNING or here.lost != self.lost else "OP 啟動了" if not free else None) or self.let_go()
      if why:
        self.end(why)
        running = False
      elif stale:
        shown = self.show("停，踩煞車", "在等車速", self.pose(here))
        return shown, {"session": self.session, "stop": True, "steer": False} if self.last is None or gear not in ("D", "R") else \
                      {"session": self.session, "stop": True, "steer": True, "angle": self.side * self.last}
    pose = self.pose(here)
    steer, say, hint, go = None, "", "", None
    if running and self.loose and not self.by_hand:  # from here on the driver turns the wheel, to the end: one kind of order, and no taking back
      self.by_hand, self.last, self.halt = True, None, True
      self.session += 1
    near = self.NEAR_BY_HAND if self.by_hand else self.TURNED
    self.measure(now, wheel_now)
    if self.stage == "ahead":
      go = self.ahead - (here.way - self.from_way)
      steer = self.angle
      if standing and self.stopping:
        self.think(pose, here)
        say, steer = "煞車踩住", self.last
      elif gear != "D":
        say, steer = "踩住煞車，掛 D", self.last  # let go of, a turned wheel can not be taken hold of again
      elif not self.rolling and abs(self.side * wheel_now - self.angle) > near and here.way - self.from_way < 0.1:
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
      straight = self.straight - (here.way - self.from_way)
      if straight > 0.05:
        ahead_of_it = move(pose, 0.0, -straight)
      start = 0.0 if straight > 0.05 else wheel(back_bend(pose, self.space))
      go = self.space.end - pose[1]
      if gear != "R":
        say, steer, self.rolling = "踩住煞車，掛 R", self.last, False
      elif not self.rolling and abs(self.side * wheel_now - start) > near and standing:
        say, hint, steer = "煞車踩住", "方向盤在轉", start
      elif go < 0.25:
        say, steer = "停，踩煞車", 0.0
        if standing:
          self.stage = "done"
          self.result = round((pose[0] - self.space.middle) * 100), round(math.degrees(pose[2]) + 90), round((self.space.end - pose[1]) * 100)
      else:
        self.rolling = True
        steer = start if standing or straight > 0.05 else back_angle(pose, self.side * wheel_now, speed, self.space, self.rate)
        self.fast = speed > (self.SLOW if self.fast else self.FAST)
        say, hint = "太快了，慢一點" if self.fast else "慢慢倒車", f"看後面，還有 {go:.1f} m"
        if now - self.checked > 0.25:
          self.checked = now
          if straight > 0.05:
            rest = [pose] + way_back(ahead_of_it, self.space, 0.0, max(speed, 0.3), self.rate)
          else:
            rest = way_back(pose, self.space, self.side * wheel_now, max(speed, 0.3), self.rate)
          self.least, self.path = self.space.room(rest[::2]), rest[::8]
          self.crooked = abs(rest[-1][0] - self.space.middle) > self.CROOKED[0] or abs(rest[-1][2] + math.pi / 2) > self.CROOKED[1]
        # one reason to stop at a time, and it stays until the car stands: a limit that comes and goes made it stop 20 times in one parking
        behind = abs(self.side * wheel_now - steer)
        self.catching = not self.by_hand and straight <= 0.05 and (behind > self.CAUGHT_UP if self.catching else self.crooked and behind > self.LAG)
        self.stopped |= self.kept is None and self.least < STOP_MARGIN  # nothing is beside a place where we stood, and it never sends us out again
        if self.stopped and not standing:
          say, hint = "停！踩煞車", "會擦到旁邊的格子"
        elif self.catching:
          say, hint = ("煞車踩住", "方向盤在轉") if standing else ("停一下，踩煞車", "等方向盤轉過來")
        elif self.stopped:
          self.think(pose, here)
          say, hint, steer = "煞車踩住", "換個角度再來", self.last
    if self.stage == "done":
      off, turned, short = self.result
      say, steer = "停好了，掛 P", None
      hint = f"偏{'左' if off * self.side > 0 else '右'} {abs(off)} 公分，歪 {abs(turned)} 度"
      if self.kept is not None:
        hint = f"跟你剛才停的比：{hint}，{'少倒' if short > 0 else '多倒'} {abs(short)} 公分"
    if self.stage == "end":
      say, hint, steer = "踩煞車", self.why, None
    if self.by_hand and self.stage in ("ahead", "back"):
      say, hint = self.hand(say, hint, steer, self.side * wheel_now, standing)
      shown = self.show(say, hint, pose)
      return shown, {"session": self.session, "stop": True, "steer": False}
    if running and steer is not None and not say.startswith("停") and not self.steady():
      say, hint = ("踩住煞車", "方向機準備中，等它握穩") if standing else ("停，踩煞車", "方向機放掉了")
    shown = self.show(say, hint, pose)
    self.last = steer
    if steer is not None:
      self.off_until = now + 1.0
      return shown, {"session": self.session, "stop": True, "steer": True, "angle": self.side * steer}
    return shown, {"session": self.session, "stop": True, "steer": False} if now < self.off_until else None

  def hand(self, say, hint, angle, wheel_now, standing):
    """The same with the driver at the wheel. angle: what is right now, None while the wheel does not matter, positive to the row's side"""
    if self.halt:
      if not standing:
        return "停，踩煞車", "方向機放掉了，接下來你來轉"
      self.halt = False
    if say.startswith("停") or angle is None:
      return say, hint
    more = self.side * (angle - wheel_now)
    turn = f"方向盤往{'左' if more > 0 else '右'} {abs(more):.0f} 度"
    if standing and abs(more) > self.NEAR_BY_HAND:
      return "你來轉方向盤", f"煞車踩住，{turn}"
    if abs(more) > self.FAR_BY_HAND:
      return "停，踩煞車", turn
    return say, (turn if abs(more) > 10.0 else "方向盤保持這樣") + (f"，{hint}" if hint else "")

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
