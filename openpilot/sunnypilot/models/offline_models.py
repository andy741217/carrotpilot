"""Read optional, repository-local Chestnut model bundles."""
import hashlib
import json
import re
from functools import lru_cache
from pathlib import Path

from openpilot.common.swaglog import cloudlog

LIBRARY_ROOT = Path(__file__).resolve().parent / "library"


@lru_cache(maxsize=1)
def _load_library():
  bundles = {}
  paths = {}
  for manifest in sorted(LIBRARY_ROOT.glob("*/manifest.json")):
    try:
      data = json.loads(manifest.read_text(encoding="utf-8"))
      source = data["source"]
      if source not in ("chestnut", "qcom"):
        raise ValueError("unknown model source")
      for bundle in data["bundles"]:
        verified = {}
        if not bundle.get("models"):
          raise ValueError("empty bundle")
        for model in bundle["models"]:
          artifact = model["artifact"]
          name = artifact["file_name"]
          uri = artifact["download_uri"]
          digest = uri["sha256"]
          if not name or Path(name).name != name or "/" in name or "\\" in name or uri["url"] != "bundled://" + name:
            raise ValueError("invalid bundled artifact name or URI")
          if not re.fullmatch(r"[0-9a-f]{64}", digest):
            raise ValueError("invalid SHA256")
          path = (manifest.parent / name).resolve()
          if path.parent != manifest.parent.resolve():
            raise ValueError("artifact outside bundle directory")
          fallback = uri.get("fallback_url")
          valid = False
          if path.is_file():
            with path.open("rb") as f:
              valid = hashlib.file_digest(f, "sha256").hexdigest() == digest
          if not valid:
            if not fallback or not fallback.startswith("https://"):
              raise ValueError(f"Missing or invalid bundled artifact: {name}")
            uri["url"] = fallback
            continue
          if name in paths and paths[name] != path:
            raise ValueError(f"duplicate bundled filename: {name}")
          verified[name] = path
        paths.update(verified)
        bundles.setdefault(source, []).append(bundle)
    except (OSError, ValueError, KeyError, TypeError) as e:
      cloudlog.warning(f"Skipping offline model manifest {manifest}: {e}")
  return bundles, paths


def bundled_models(source: str) -> list:
  return _load_library()[0].get(source, [])


def bundled_model_path(uri: str, filename: str) -> str | None:
  if uri != "bundled://" + filename:
    return None
  path = _load_library()[1].get(filename)
  return str(path) if path is not None else None
