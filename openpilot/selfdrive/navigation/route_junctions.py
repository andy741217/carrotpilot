"""The junctions that lie on the route, for the T junction rule of the EV6 (junction_control.py). Out of the offline map that also makes the routes
(offline_route.py): it knows at each of them which roads leave it, how big they are, where we go on and whether there is a traffic light. A bridge that
passes above our road is no junction there.

It looks at the next STRETCH of the route at a time, and again when most of that is driven. That a light is missing on the map does not mean that there is none.
"""
import json
import math
from typing import NamedTuple

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters, nearest_segment

STEM, THROUGH = "stem", "through"          # as in t_junction.py
LEFT, RIGHT, ON = "left", "right", "straight"
STRETCH, AGAIN = 3000.0, 800.0             # m
BEFORE, GONE = 40.0, -20.0                 # m behind us that are asked for too, and from where on a junction is behind us
SHOW = 250.0                               # m ahead
TOGETHER = 12.0                            # m between two nodes of one junction, when the map does not say that they belong together
SAME, STRAIGHT = 40.0, 40.0                # degrees: directions that are one road, the way on
BACK = 145.0                               # degrees, from there on it is the road that we come from
ROADS = ("road", "ramp", "turn_channel", "living_street", "alley", "service_road", "track")  # no parking aisles, driveways or paths
LANES = {"motorway": 4, "trunk": 4, "primary": 4, "secondary": 4, "tertiary": 2, "unclassified": 2, "residential": 2, "service_other": 1}
TYPE = "junction"


class RouteJunction(NamedTuple):
  at: float              # m along the route
  before: float          # m from there back to the edge of the other road
  role: str
  side: str              # THROUGH: where the other road is, else empty
  way: str               # where the route goes
  light: bool
  own_lanes: int
  other_lanes: int

  @property
  def matters(self) -> bool:
    """We have to give way, or turn across somebody. Else our road just goes on"""
    return self.role == STEM or self.way == LEFT or self.other_lanes > self.own_lanes


def decode(text):
  """[(longitude, latitude)] of a line with 6 digits"""
  out, at, value = [], 0, [0, 0]
  while at < len(text):
    for k in (0, 1):
      shift = result = 0
      while True:
        byte = ord(text[at]) - 63
        at += 1
        result |= (byte & 0x1f) << shift
        shift += 5
        if byte < 0x20:
          break
      value[k] += ~(result >> 1) if result & 1 else result >> 1
    out.append((value[1] / 1e6, value[0] / 1e6))
  return np.array(out, dtype=np.float64).reshape(-1, 2)


def turned(into, out) -> float:
  """Degrees from one heading to another, left positive"""
  return (into - out + 180.0) % 360.0 - 180.0


def groups(turns):
  """Directions that are one road together: [(degrees, lanes)]"""
  found = []
  for angle, lanes in sorted(turns):
    if found and angle - found[-1][-1][0] < SAME:
      found[-1].append((angle, lanes))
    else:
      found.append([(angle, lanes)])
  return [((g[0][0] + g[-1][0]) / 2, max(q[1] for q in g)) for g in found]


def half(lanes) -> float:
  return lanes * 1.6 + 1.8 if lanes > 2 else lanes * 1.6 + 1.0


def judge(into, out, nodes, at) -> RouteJunction | None:
  """into, out: the edges of our way before and behind it. nodes: the ends of edges that belong to it"""
  own, heading = LANES.get(into.get("road_class"), 2), into["end_heading"]
  others, one_way = [], False
  for node in nodes:
    for edge in node.get("intersecting_edges") or ():
      if edge.get("driveability", "none") == "none" or edge.get("use") not in ROADS:
        continue
      angle = turned(heading, edge["begin_heading"])
      if abs(angle) < BACK:
        others.append((angle, LANES.get(edge.get("road_class"), 2)))
        one_way |= edge["driveability"] != "both"
  if not others:
    return None
  turn = turned(heading, out["begin_heading"])
  way = ON if abs(turn) < STRAIGHT else LEFT if turn > 0 else RIGHT
  arms = groups(others + [(turn, LANES.get(out.get("road_class"), 2))])
  on, sides = [a for a in arms if abs(a[0]) < STRAIGHT], [a for a in arms if abs(a[0]) >= STRAIGHT]
  if not sides:
    return None  # a fork
  other = max(sides, key=lambda a: a[1])
  both = any(a[0] > 0 for a in sides) and any(a[0] < 0 for a in sides)
  if both and (not on or other[1] > own):  # our road ends, or crosses a bigger one: who comes there matters in the same way
    role, side = STEM, ""
  elif on or way != ON:
    role, side = THROUGH, way if way != ON else LEFT if other[0] > 0 else RIGHT
  else:
    return None
  if not on and not both:
    return None  # a bend
  # a divided road begins with one of its halves
  wide = half(max(other[1] // 2, 1) if one_way and other[1] > 2 else other[1])
  light = any(node.get("traffic_signal") for node in nodes) or bool(into.get("traffic_signal"))
  return RouteJunction(at, wide / max(abs(math.sin(math.radians(other[0]))), 0.5), role, side, way, light, own, other[1])


def junctions(answer, begin) -> list[RouteJunction]:
  """answer: trace_attributes of Valhalla for a piece of the route that begins at begin, m along it"""
  edges, far = answer["edges"], cumulative_distance(decode(answer["shape"])) + begin
  found, i = [], 0
  while i < len(edges) - 1:
    nodes, k = [edges[i].get("end_node") or {}], i + 1
    while k < len(edges) - 1:  # further nodes of the same junction
      e = edges[k]
      if not e.get("internal_intersection") and far[e["end_shape_index"]] - far[e["begin_shape_index"]] > TOGETHER:
        break
      nodes.append(e.get("end_node") or {})
      k += 1
    junction = judge(edges[i], edges[k], nodes, float(far[edges[i]["end_shape_index"]]))
    if junction is not None:
      found.append(junction)
    i = k
  return found


class RouteJunctions:
  """navd's part"""
  def __init__(self, router):
    self.router = router
    self.forget()

  def forget(self):
    self.route, self.found, self.until = None, [], -math.inf

  def look(self, geometry, step, along) -> list[dict]:
    """The entries for the message. geometry: the lines of all steps. along: m on the line of this step"""
    if self.route is not geometry:
      self.forget()
      self.route = geometry
      self.starts = np.concatenate(([0.0], np.cumsum([cumulative_distance(line)[-1] for line in geometry])))
      self.line = np.concatenate(geometry)
      self.far = cumulative_distance(self.line)
    here = float(self.starts[step]) + along
    if here > self.until - AGAIN and self.until < self.far[-1]:
      self.read(here)
    ahead = [j for j in self.found if GONE < j.at - here < SHOW]
    first = next((j for j in ahead if j.matters), None)
    plain = next((j for j in ahead if not j.matters and (first is None or j.at < first.at)), None)
    return [entry(j, here) for j in (first, plain) if j is not None]

  def read(self, here):
    a = max(int(np.searchsorted(self.far, here - BEFORE)) - 1, 0)
    b = min(int(np.searchsorted(self.far, here + STRETCH)) + 1, len(self.far))
    line = self.line[a:b]
    line = line[np.concatenate(([True], np.any(np.diff(line, axis=0) != 0.0, axis=1)))]
    self.until = float(self.far[b - 1])  # also when it fails: not again at once
    question = {"shape": [{"lon": lon, "lat": lat} for lon, lat in line.tolist()], "costing": "auto"}
    with self.router.lock:
      actor = self.router._open()
      try:
        answer = json.loads(actor.trace_attributes(json.dumps(question | {"shape_match": "edge_walk"})))
      except Exception:  # a route that is not from this map
        answer = json.loads(actor.trace_attributes(json.dumps(question | {"shape_match": "map_snap"})))
    begin = self.place(decode(answer["shape"])[0], a, b)
    self.found = junctions(answer, begin)

  def place(self, point, a, b) -> float:
    """m along the route of a point near its piece a to b"""
    line = self.line[a:b]
    local = local_meters(line, point)
    i, share, _ = nearest_segment(local[:-1][:20], local[1:][:20], np.zeros(2))
    return float(self.far[a + i] + share * (self.far[a + i + 1] - self.far[a + i]))


def entry(j, here) -> dict:
  return {"distance": j.at - here, "type": TYPE,
          "modifier": "|".join((f"{j.before:.1f}", j.role, j.side, j.way, str(int(j.light)), str(j.own_lanes), str(j.other_lanes)))}


def read_entries(nav) -> list[RouteJunction]:
  """Out of navInstruction, at: m from the car's position"""
  out = []
  for m in nav.allManeuvers:
    parts = m.modifier.split("|")
    if m.type != TYPE or len(parts) != 7 or not math.isfinite(m.distance) or parts[1] not in (STEM, THROUGH) or parts[3] not in (LEFT, RIGHT, ON):
      continue
    out.append(RouteJunction(float(m.distance), float(parts[0]), parts[1], parts[2], parts[3], parts[4] == "1", int(parts[5]), int(parts[6])))
  return out
