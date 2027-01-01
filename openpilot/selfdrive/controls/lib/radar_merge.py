"""EV6: one vehicle, one target. For the choice of the car ahead (radard.py) and for cars that cut in.

radarTracks.points has the front radar's targets and, as corner180, the objects of the car's own camera. Both report the same car, and the camera puts
it up to an eighth too near or too far. The lead went from one to the other and back: 19 jumps of 4 to 8 m in one minute behind one car (2027-01-01).
So where the radar has a car, its word counts and the camera's double is left out. When the radar loses it, the camera goes on with it at the place
where the radar had it, and under its number.

Nothing that only one of them sees is ever left out.
"""
import math

RADAR, CAMERA = "frontRadar", "corner180"
SIDE, SPEED = 1.3, 2.5      # m and m/s between two reports of one vehicle
NEARER, FARTHER = (2.0, 0.14), (4.0, 0.16)  # m, or that share of the distance, that the camera may be off. Something that stands before a car is
                                            # a target of its own, at the latest when we come near
LEARN = 0.2                 # of the way to the measured difference per cycle
GOES_ON = 1.0               # s that the camera speaks for the radar
FORGET = 3.0                # s until the camera's own distance counts again


class Link:
  __slots__ = ("number", "off", "t")

  def __init__(self, number, off, t):
    self.number, self.off, self.t = number, off, t


class RadarMerge:
  def __init__(self):
    self.links = {}  # number of the camera's object -> Link to the radar's target

  def update(self, points, now):
    """points: [(number, source, dRel, yRel, vRel)], what has been measured. Returns {number: [dRel, yRel, vRel]} with every vehicle once"""
    radar = [p for p in points if p[1] == RADAR]
    out = {p[0]: [p[2], p[3], p[4]] for p in points if p[1] != CAMERA}
    links = {}
    for number, source, d, y, v in points:
      if source != CAMERA:
        continue
      link = self.links.get(number)
      same = [(abs(d - (link.off if link is not None else 0.0) - r[2]) + 2.0 * abs(y - r[3]) + abs(v - r[4]), r) for r in radar
              if -max(NEARER[0], NEARER[1] * r[2]) < d - r[2] < max(FARTHER[0], FARTHER[1] * r[2]) and abs(y - r[3]) < SIDE and abs(v - r[4]) < SPEED]
      if same:
        r = min(same, key=lambda s: s[0])[1]
        off = d - r[2]
        if link is None or link.number != r[0]:
          link = Link(r[0], off if link is None else link.off + LEARN * (off - link.off), now)
        else:
          link.off += LEARN * (off - link.off)
          link.t = now
        links[number] = link
        continue
      if link is None or now - link.t > FORGET:
        out[number] = [d, y, v]
        continue
      links[number] = link
      age = now - link.t
      off = link.off * min(max((FORGET - age) / (FORGET - GOES_ON), 0.0), 1.0)
      name = link.number if age < GOES_ON and link.number not in out else number
      out[name] = [max(d - off, 0.0), y, v]
    self.links = links
    return out


def measured(points):
  """What radard may choose a lead from: see RadarD.update"""
  return [(p.trackId, str(p.radarSource), p.dRel, p.yRel, p.vRel) for p in points
          if p.dRel >= 0 and (p.measured or p.dRel > 0) and str(p.radarSource) != "corner430" and math.isfinite(p.dRel + p.yRel + p.vRel)]
