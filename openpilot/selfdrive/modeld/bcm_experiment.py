"""Pinned artifacts for the experimental BCM chestnut branch."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

MODEL_SHA = "0ee511a7f230d5055e0ad0a4861a3c38f9d421a73721618f1fbb4dc50a04ae97"
MODEL_URL = "https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/models/recompiled1/model-Behavior%20Conditioning%20Model%20%28December%2008%2C%202026%29-922/driving_behavior_conditioning_model_december_08_2026_tinygrad.pkl"
MODEL_SIZE = 796195965
CHECKPOINT = "2731feda-dc65-4944-a68a-fe71d5af5bd0/16384/2830994e-d7c2-4b46-83df-48d01d2efcd3/24576"
RUNTIME_REPO = "https://github.com/sunnypilot/tinygrad.git"
RUNTIME_COMMIT = "611a8f6b5e8af1618595b84c70d1c79f8e9d9ae8"
RUNTIME_DIR = "runtime-" + RUNTIME_COMMIT[:16]
MANIFEST_URL = "https://github.com/andy741217/carrotpilot/tree/bcm-chestnut-test"


def model_entry():
  return {"model_id": "sunnypilot-bcm-20261208", "filename": "big_driving_tinygrad.pkl",
          "size": MODEL_SIZE, "sha256": MODEL_SHA, "url": MODEL_URL}


def worker_manifest():
  return {"format": "comma-generic-onnx", "serialization": "sptgpln1", "gpu_arch": "gfx1200",
          "protocol": 1, "model_sha256": MODEL_SHA, "model_checkpoint": CHECKPOINT,
          "pickle": {"url": MODEL_URL, "size": MODEL_SIZE, "sha256": MODEL_SHA},
          "runtime": {"git_commit": RUNTIME_COMMIT, "repo": RUNTIME_REPO},
          "runtime_directory": RUNTIME_DIR}


def runtime_ready(runtime):
  try:
    return ((runtime / ".bcm-runtime-commit").read_text().strip() == RUNTIME_COMMIT
            and (runtime / "tinygrad/__init__.py").is_file()
            and (runtime / "examples/openpilot/compile_warp.py").is_file())
  except OSError:
    return False


def installed(root):
  try:
    if (root / "rejected").exists() or json.loads((root / "installed.json").read_text()) != worker_manifest():
      return None
    model = root / "model.pkl"
    if model.stat().st_size == MODEL_SIZE and runtime_ready(root / RUNTIME_DIR):
      return model
  except (OSError, ValueError):
    pass
  return None


def install_runtime(root):
  target = root / RUNTIME_DIR
  if runtime_ready(target):
    return
  if target.exists():
    raise ValueError("incomplete BCM runtime directory")
  env = dict(os.environ, GIT_LFS_SKIP_SMUDGE="1", GIT_TERMINAL_PROMPT="0")
  with tempfile.TemporaryDirectory(prefix=".bcm-runtime-", dir=root) as stage:
    checkout = Path(stage) / "checkout"
    output = Path(stage) / "runtime"
    output.mkdir()
    def git(*args):
      return subprocess.run(["git", *args], cwd=checkout, env=env, check=True,
                            timeout=180, stdout=subprocess.PIPE, text=True).stdout.strip()
    checkout.mkdir()
    git("init", "-q")
    git("remote", "add", "origin", RUNTIME_REPO)
    git("config", "remote.origin.promisor", "true")
    git("config", "remote.origin.partialclonefilter", "blob:none")
    git("sparse-checkout", "init", "--cone")
    git("sparse-checkout", "set", "tinygrad", "examples/openpilot")
    git("fetch", "--depth=1", "--filter=blob:none", "origin", RUNTIME_COMMIT)
    git("-c", "advice.detachedHead=false", "checkout", "--detach", RUNTIME_COMMIT)
    if git("rev-parse", "HEAD") != RUNTIME_COMMIT:
      raise ValueError("BCM tinygrad commit mismatch")
    (output / "examples").mkdir()
    shutil.copytree(checkout / "tinygrad", output / "tinygrad")
    shutil.copytree(checkout / "examples/openpilot", output / "examples/openpilot")
    (output / ".bcm-runtime-commit").write_text(RUNTIME_COMMIT + "\n")
    if not runtime_ready(output):
      raise ValueError("BCM tinygrad runtime is incomplete")
    os.replace(output, target)


def ensure_installed(root, source, download, sha256, progress):
  if result := installed(root):
    if sha256(result) == MODEL_SHA:
      return result
  if (root / "rejected").exists():
    return None
  root.mkdir(parents=True, exist_ok=True)
  target = root / "model.pkl"
  if not target.exists() and source.is_file() and source.stat().st_size == MODEL_SIZE and sha256(source) == MODEL_SHA:
    try:
      os.link(source, target)
    except OSError:
      shutil.copyfile(source, target)
  download(worker_manifest()["pickle"], target, progress)
  install_runtime(root)
  marker = root / "installed.json.tmp"
  marker.write_text(json.dumps(worker_manifest(), indent=2))
  os.replace(marker, root / "installed.json")
  return target
