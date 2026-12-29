"""Real places, so that the notes of the release show whether the map is any good"""
import json, resource, time
import valhalla
config = json.load(open("config.json"))
config["mjolnir"]["tile_dir"] = ""
json.dump(config, open("check.json", "w"))
actor = valhalla.Actor("check.json")
PLACES = {"台南車站": (22.9971, 120.2126), "安平古堡": (23.0015, 120.1606), "奇美博物館": (22.9347, 120.2260), "台北車站": (25.0478, 121.5170),
          "高雄車站": (22.6394, 120.3021), "花蓮車站": (23.9931, 121.6011), "日月潭": (23.8652, 120.9160), "台中車站": (24.1369, 120.6869)}
for a, b in (("台南車站", "安平古堡"), ("安平古堡", "台南車站"), ("台南車站", "奇美博物館"), ("台中車站", "日月潭"), ("台北車站", "高雄車站"), ("台北車站", "花蓮車站")):
  start = time.time()
  q = {"locations": [dict(zip(("lat", "lon"), PLACES[p])) for p in (a, b)], "costing": "auto", "format": "osrm", "shape_format": "geojson",
       "banner_instructions": True, "language": "zh-CN"}
  route = json.loads(actor.route(json.dumps(q)))["routes"][0]
  steps = route["legs"][0]["steps"]
  sides = {s["driving_side"] for s in steps}
  if sides != {"right"}:
    raise SystemExit(f"driving side {sides}")
  print(f"{a} -> {b}: {route['distance'] / 1000:.1f} km, {route['duration'] / 60:.0f} min, {len(steps)} steps, {1000 * (time.time() - start):.0f} ms")
  if route["distance"] < 15000:
    for s in steps:
      print("   ", round(s["distance"]), "m", s["maneuver"]["type"], s["maneuver"].get("modifier", ""), s["name"])
print("memory", resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024, "MB")
