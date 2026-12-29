import hashlib, json, sys, time
from pathlib import Path
out = Path(sys.argv[1])
def about(p):
  return {"name": p.name, "size": p.stat().st_size, "sha256": hashlib.file_digest(open(p, "rb"), "sha256").hexdigest()}
json.dump({"made": time.strftime("%Y-%m-%d"), "tiles": about(next(out.glob("*.tar.zst"))) | {"unpacked": Path("tiles.tar").stat().st_size},
           "engine": about(next(out.glob("*.whl")))}, open(out / "manifest.json", "w"), indent=1)
