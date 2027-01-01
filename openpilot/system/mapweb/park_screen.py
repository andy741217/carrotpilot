"""What the phone shows of a parking, for the device's own screen as well: a file in memory. selfdrive/ui/mici/onroad/park_page.py reads it"""
import json
import os

FILE = "/dev/shm/ev6_park_page"
EVERY = 0.2  # s


class ParkScreen:
  def __init__(self, path=FILE):
    self.path, self.told, self.at = path, None, 0.0

  def show(self, guide, now):
    said = guide and (guide["stage"], guide["ready"], guide["say"], guide["hint"])
    if said == self.told and (guide is None or 0.0 <= now - self.at < EVERY):
      return
    self.told, self.at = said, now
    try:
      with open(self.path + ".new", "w") as f:
        json.dump({"time": now, "guide": guide}, f, ensure_ascii=False)
      os.replace(self.path + ".new", self.path)
    except OSError:  # the phone goes on without it
      pass
