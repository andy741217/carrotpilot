"""taiwan.osm.pbf -> tiles.tar, one file that the C4 reads in place"""
import json, subprocess, sys
from pathlib import Path
from valhalla.config import get_config
here = Path.cwd()
(here / "tiles").mkdir(exist_ok=True)
config = get_config(tile_extract="", tile_dir=str(here / "tiles"), verbose=False)
config["mjolnir"]["tile_extract"] = str(here / "tiles.tar")
config["mjolnir"]["admin"] = str(here / "admins.sqlite")  # which side of the road, and the names of the counties
config["mjolnir"]["timezone"] = ""
Path("config.json").write_text(json.dumps(config))
for tool, *args in (["valhalla_build_admins", sys.argv[1]], ["valhalla_build_tiles", sys.argv[1]], ["valhalla_build_extract", "-v", "-O"]):
  print("==", tool, flush=True)
  subprocess.run([tool, "-c", "config.json", *args], check=True)
