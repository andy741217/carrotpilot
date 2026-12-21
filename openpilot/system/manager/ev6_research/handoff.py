"""Read-only EV6 event correlations. Never infer object identity from timing."""
from collections import deque

from openpilot.system.manager.ev6_research.decoder import CORNERS, SideEntry, decode

NEAR = {0x272: "L", 0x28a: "R"}  # slots 14..20, provisional side-facing group
MS = 1_000_000


class Handoff:
  def __init__(self):
    self.entry = SideEntry()
    self.bcw = {}
    self.runs = {s: deque(maxlen=5) for s in "LR"}
    self.last_run = {}
    self.events = deque(maxlen=16)

  def sector(self, t, side, scan):
    # A short continuous return in the same or neighboring bins, with fresh BCW.
    run = self.runs[side]
    stamp = self.bcw.get(side)
    if stamp is None or not 0 <= t - stamp < 150 * MS:
      run.clear()
      return
    options = [(v, j + 14) for j, (v, code, _) in enumerate(scan) if 100 <= v <= 630 and code != 13]
    if not options:
      run.clear()
      return
    if run:
      u, last, slot = run[-1]
      close = [(v, j) for v, j in options if abs(v - last) <= 70 and abs(j - slot) <= 2]
      if close and 20 * MS <= t - u <= 85 * MS:
        options = sorted(close, key=lambda p: abs(p[0] - last))
      else:
        run.clear()
    v, j = options[0] if run else min(options)
    run.append((t, v, j))
    if len(run) == 5 and t - run[0][0] >= 150 * MS:
      self.last_run[side] = (t, v, j)

  def observe(self, t, bus, address, data):
    if bus == 0 and address == 0x1ba and len(data) == 24:
      flags = next(decode(bus, address, data))
      for side, key in (("L", "left"), ("R", "right")):
        if flags[key] in (1, 2):
          self.bcw[side] = t
        else:
          self.bcw.pop(side, None)
          self.runs[side].clear()
    elif bus == 1 and address in CORNERS and len(data) == 32:
      for row in decode(bus, address, data):
        marker = self.entry.observe(t, row)
        if not marker:
          continue
        side = marker[-1]
        e = dict(t=t, side=side, object_id=row["object_id"], entry_x=row["x_m"],
                 entry_y=row["y_m"], vx=row["vx_mps"], prior_ms=None, echo_ms=None)
        run = self.last_run.pop(side, None)
        self.runs[side].clear()
        if run and 0 <= t - run[0] <= 2000 * MS:
          e.update(prior_ms=round((t-run[0])/MS), range_m=run[1]/100, slot=run[2])
        self.events.append(e)
    elif bus == 128 and address == 0x1ea and len(data) == 32:
      # ECAN transmit echo only. Does not prove that the cluster displayed the target.
      bits = int.from_bytes(data, "little")
      for side, flag, start in (("L", 72, 46), ("R", 96, 75)):
        d = ((bits >> start) & 2047) / 10
        if (bits >> flag) & 7 != 1 or not 0.2 <= d <= 10:
          continue
        for e in reversed(self.events):
          dt = t - e["t"]
          if dt > 500 * MS:
            break
          if dt >= 0 and e["side"] == side:
            predicted = e["entry_x"] + e["vx"] * dt / 1e9
            if e["echo_ms"] is None and abs(d - predicted) <= 1.5:
              e.update(echo_ms=round(dt/MS), front_m=d)
            break

  def recent(self, t):
    return [e for e in self.events if 0 <= t - e["t"] < 2_000 * MS]
