"""Reads allAround, the one list of the vehicles around us, for those that need it. Without it, or when it is old, nobody is known to be there, which is
not the same as an empty road: ask alive()"""
import math

import openpilot.cereal.messaging as messaging

FRESH = 0.3      # s
REAR = 2.1       # m from the middle of a vehicle to its rear bumper, as for the radars
OURS = 4.68      # m, our length
HALF_LANE = 1.75


class Around:
  def __init__(self):
    self.sock, self.vehicles, self.t = None, (), -math.inf
    self.front = self.corner = False

  def receive(self):
    if self.sock is None:
      self.sock = messaging.sub_sock("allAround", conflate=True)
    msg = messaging.recv_one_or_none(self.sock)
    if msg is not None:
      self.take(msg.allAround, msg.logMonoTime * 1e-9)

  def take(self, data, t):
    self.vehicles, self.front, self.corner, self.t = data.vehicles, data.front, data.corner, t

  def forget(self):
    self.sock, self.vehicles, self.t, self.front, self.corner = None, (), -math.inf, False, False

  def alive(self, now) -> bool:
    """The corner radars look beside and behind us"""
    return 0.0 <= now - self.t < FRESH and self.corner
