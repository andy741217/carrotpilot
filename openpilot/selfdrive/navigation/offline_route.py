"""Routes without the internet: Valhalla (MIT) on a map of Taiwan from OpenStreetMap (ODbL), both in ROOT. offline_map.py puts them there.

Valhalla answers in the format of Mapbox, so navd and the phone page use its routes as they are. It knows no traffic. Whoever calls falls back on
Mapbox when it fails.
"""
import json
import sys
import threading
from pathlib import Path

import numpy as np

from openpilot.selfdrive.navigation.route import SIDES, TURN_KINDS, signed_corner

ROOT = Path("/data/valhalla")
PARAM = "Ev6OfflineRoute"
ENGINE, TILES, MANIFEST = "engine", "taiwan-tiles.tar", "manifest.json"
HEADING_TOLERANCE = 60  # degrees, a street in the direction of the car
ARRIVED = "抵達目的地"
# Where a street has no name Valhalla writes a sentence, in simplified Chinese
WORDS = {"left": "左轉", "right": "右轉", "slight left": "靠左", "slight right": "靠右", "sharp left": "向左急轉", "sharp right": "向右急轉", "uturn": "迴轉"}
KINDS = {"arrive": ARRIVED, "on ramp": "進入匝道", "off ramp": "從出口離開", "roundabout": "進入圓環", "rotary": "進入圓環",
         "exit roundabout": "離開圓環", "exit rotary": "離開圓環", "merge": "匯入車道"}
ONWARD = 1000.0  # m behind a turn into a street without a name, where the next name still tells which turn it is
TURNS = 25.0  # degrees, less is no turn


def installed(root=None) -> bool:
  root = root or ROOT
  return all((root / name).exists() for name in (ENGINE, TILES, MANIFEST))  # the manifest comes last


def enabled(params, root=None) -> bool:
  try:
    return bool(params.get(PARAM)) and installed(root)
  except Exception:  # params library from before the setting existed
    return False


def check_turns(steps):
  """Valhalla says "continue right" also where the street goes straight on. A left or right that the line does not show becomes straight on: the car
  would signal for it, and could turn"""
  for before, step in zip(steps, steps[1:], strict=False):
    said = [step["maneuver"]] + [banner["primary"] for banner in before["bannerInstructions"]]
    if not any(m.get("type") in TURN_KINDS and m.get("modifier") in SIDES for m in said):
      continue
    lines = [np.array(s["geometry"]["coordinates"], dtype=np.float64).reshape((-1, 2)) for s in (before, step)]
    angle = signed_corner(*lines)
    side = None if abs(angle) < TURNS else "left" if angle > 0 else "right"
    for m in said:
      if m.get("type") in TURN_KINDS and m.get("modifier") in SIDES and SIDES[m["modifier"]] != side:
        m["modifier"] = "straight"


def name_turns(steps):
  """What the banners say: the name of the street after the turn. Without one "往" and the next name, or "從" and the street that the car leaves"""
  for i, step in enumerate(steps):
    for banner in step["bannerInstructions"]:
      primary = banner["primary"]
      if primary.get("type") == "arrive":
        primary["text"] = ARRIVED
      elif primary.get("text", "").endswith("。"):
        words, gone = KINDS.get(primary.get("type")) or WORDS.get(primary.get("modifier"), "直行"), 0.0
        for later in steps[i + 1:]:
          if later.get("name") and later["maneuver"].get("type") != "arrive" and gone <= ONWARD:
            words = "往" + later["name"]
            break
          gone += later["distance"]
        else:
          words = "從" + step["name"] if step.get("name") else words
        primary["text"] = words


class OfflineRouter:
  def __init__(self, root=None):
    self.root = root or ROOT
    self.lock = threading.Lock()  # one question at a time
    self.actor, self.made = None, None

  def _open(self):
    made = (self.root / MANIFEST).stat().st_mtime_ns
    if self.actor is None or made != self.made:
      engine = str(self.root / ENGINE)
      if engine not in sys.path:
        sys.path.append(engine)
      import valhalla
      from valhalla.config import get_config
      config = get_config(tile_extract=str(self.root / TILES), tile_dir=str(self.root), verbose=False)
      config["mjolnir"]["tile_dir"] = config["mjolnir"]["admin"] = config["mjolnir"]["timezone"] = ""
      config["mjolnir"]["max_cache_size"] = 64 << 20
      self.actor, self.made = valhalla.Actor(config), made
    return self.actor

  def routes(self, origin, destination, degrees=None, others=0) -> list[dict]:
    """The best route and up to so many others, like "routes" of Mapbox directions. origin, destination: (longitude, latitude). degrees: where the
    car points, None = not known. Raises when there is no way"""
    start = {"lon": origin[0], "lat": origin[1]}
    question = {"locations": [start, {"lon": destination[0], "lat": destination[1]}], "costing": "auto", "format": "osrm", "shape_format": "geojson",
                "banner_instructions": True, "language": "zh-CN", "units": "kilometers", "alternates": others,
                "costing_options": {"auto": {"use_ferry": 0}}}
    with self.lock:
      actor = self._open()
      try:
        if degrees is None:
          raise ValueError("no heading")
        heading = {"heading": round(degrees) % 360, "heading_tolerance": HEADING_TOLERANCE}
        answer = actor.route(json.dumps(question | {"locations": [start | heading, question["locations"][1]]}))
      except Exception:  # also when no street near the car goes its way, as in a car park
        answer = actor.route(json.dumps(question))
    found = json.loads(answer)["routes"]
    if any(step.get("driving_side") == "left" and step.get("mode", "driving") == "driving" for route in found for step in route["legs"][0]["steps"]):
      raise ValueError("the map drives on the left")  # one without the country, seen with the first map
    for route in found:
      check_turns(route["legs"][0]["steps"])
      name_turns(route["legs"][0]["steps"])
    return found
