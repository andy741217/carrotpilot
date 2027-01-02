"""EV6: in town, a scooter that comes up from behind through the gap beside us, just when we go to that side. It only tells.

That we go there is said by the turn signal, or at low speed by the wheel. Without that nothing is said: in traffic somebody passes us all the time.

From behind no sensor tells a scooter from a car, the camera that does looks ahead. So everybody counts who comes up close beside us. When he is gone
from the radars while he was coming, behind a truck for instance, he is taken to go on as he did for a moment.

What it cannot know: one that no radar ever reported, and one that stands beside us.
"""
import math

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.around import Around
from openpilot.selfdrive.car.moving import turn_rate

PARAM = "Ev6ScooterGuard"
LEFT, RIGHT = 0, 1
EventName = custom.OnroadEventSP.EventName
TOWN, MAX_SPEED = 40 / 3.6, 60 / 3.6  # m/s. Above the first one merge_gap.py tells of the next lane, and only who is in the gap counts here
WHEEL, WHEEL_SPEED = 45.0, 30 / 3.6   # degrees to that side, and m/s up to which that is a turn
SIGNAL = 1.0             # s, the lamp blinks
NEAR, FAR, GAP = 1.3, 3.8, 2.6        # m to the side: beside us, the most, and the most above TOWN
BEHIND, FRONT = -25.0, 0.5            # m from our front bumper to its middle
BESIDE = -5.5            # m, from there on he is next to us
DRIVES, CLOSES = 2.0, 1.0             # m/s over the ground, and faster than we are
SOON = 4.0               # s until he is next to our front door
# m more or less to the side that he may be by then. With the nose turned to the left, those who drive straight on come from behind on our left and go by on
# the right: 11 of the 12 warnings for the left in the films of 2027-01-02
LOOSE = 0.6, 1.0
TRUSTED = 6              # of 10, as for what comes across
HOLD, STAYS = 0.15, 1.0  # s until we say it, and that it stays
HIDDEN = 2.5             # s that he goes on unseen
SAME = 4.0               # m: one who is there again under another number


class ScooterGuard:
  def __init__(self, CP):
    self.supported = CP.carFingerprint == "KIA_EV6"
    self.params, self.on, self.read = Params(), False, -math.inf
    self.around = Around()
    self.reset()

  def reset(self):
    self.coming = {}  # number -> [s, m ahead, m to the left, m/s over the ground], those that come up
    self.lit = [-math.inf, -math.inf]
    self.since, self.until = [None, None], [-math.inf, -math.inf]
    self.hidden = [False, False]
    self.t = None

  def update(self, sm, events, now):
    """20 times a second. An error here must never stop the planner"""
    if not self.supported:
      return
    try:
      if now - self.read > 3.0:
        self.read, self.on = now, self.params.get_bool(PARAM)
      CS = sm["carState"]
      if not self.on or CS.vEgo > MAX_SPEED or CS.gearShifter != car.CarState.GearShifter.drive:
        if self.around.sock is not None:
          self.around.forget()
        self.reset()
        return
      self.around.receive()
      for side, told in enumerate(self.decide(CS, now)):
        if told:
          events.add((EventName.scooterLeft, EventName.scooterRight)[side])
    except Exception:
      cloudlog.exception("scooter guard failed, off for this drive")
      self.supported = False

  def wants(self, CS, now):
    """Do we go to the left, to the right"""
    for i, lamp in enumerate((CS.leftBlinker and not CS.rightBlinker, CS.rightBlinker and not CS.leftBlinker)):
      if lamp:
        self.lit[i] = now
    turns = CS.steeringAngleDeg if 0.5 < CS.vEgo < WHEEL_SPEED else 0.0
    return now - self.lit[LEFT] < SIGNAL or turns > WHEEL, now - self.lit[RIGHT] < SIGNAL or turns < -WHEEL

  def follow(self, CS, now):
    """[(m ahead, m to the left, m/s over the ground, m/s to the left, seen now)] of those beside and behind us"""
    dt, self.t = 0.0 if self.t is None else min(max(now - self.t, 0.0), 0.2), now
    seen = {}
    for k in self.around.vehicles if self.around.alive(now) else ():
      if k.sure and k.trust >= TRUSTED and k.sources and k.ahead > DRIVES and BEHIND < k.x < FRONT and NEAR < abs(k.y) < FAR:
        seen[k.number] = [now, k.x, k.y, k.ahead, k.left]
    everybody = [(k.number, k.x, k.y) for k in self.around.vehicles]
    for number, one in self.coming.items():
      if number in seen or any(n == number or math.hypot(x - one[1], y - one[2]) < SAME for n, x, y in everybody):
        continue  # he is there, or somebody is right there
      one[1] += (one[3] - CS.vEgo) * dt
      if now - one[0] < HIDDEN and one[1] < FRONT:
        seen[number] = one
    self.coming = {n: one for n, one in seen.items() if one[3] - CS.vEgo > CLOSES}
    return [(x, y, v, aside, t == now) for t, x, y, v, aside in seen.values()]

  def decide(self, CS, now):
    wants, here = self.wants(CS, now), self.follow(CS, now)
    if abs(turn_rate(CS.vEgo, CS.steeringAngleDeg)) > 0.5:
      here = []  # we turn on the spot, he is somewhere else by then
    for i in (LEFT, RIGHT):
      near = []
      for x, y, v, aside, visible in here:
        side, aside = (y, aside) if i == LEFT else (-y, -aside)
        faster = v - CS.vEgo
        arrives = max(BESIDE - x, 0.0) / faster if faster > CLOSES else math.inf
        soon = arrives < SOON and NEAR - LOOSE[0] < side + aside * arrives < FAR + LOOSE[1]
        if NEAR < side < (FAR if CS.vEgo < TOWN else GAP) and (x > BESIDE or soon):
          near.append(visible)
      if not near or not wants[i]:
        self.since[i] = None
      elif self.since[i] is None:
        self.since[i] = now
      if self.since[i] is not None and now - self.since[i] >= HOLD - 1e-6:
        self.until[i], self.hidden[i] = now + STAYS, not any(near)
    return [now < until and want for until, want in zip(self.until, wants, strict=True)]
