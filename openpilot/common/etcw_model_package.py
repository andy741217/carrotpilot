"""Verified local ETCW model package and pinned sunnypilot tinygrad runtime."""
import hashlib
import json
import os
from pathlib import Path
import tarfile
import tempfile
import shutil
from pathlib import PurePosixPath

from openpilot.selfdrive.modeld.big_model import (MAX_MANIFEST_SIZE, BigModelManifest,
                                                  model_cache_dir, model_path)

KEY = 'etcw'
MODEL_ID = 'sunny-28-24-b42fec8f40'
MODEL_NAME = 'ETCW Driving (November 21, 2026)'
MODEL_SHA256 = 'b42fec8f405c8f1d98c8a5ad8ca14c99d94b3de460461113f894f4366dd72520'
MODEL_SIZE = 798295893
MODEL_FILENAME = MODEL_SHA256 + '.pkl'
RUNTIME_REF = '92b742f711c7d216fd3ed7a46a30a959e3c43bd4'
RUNTIME_ARCHIVE_SHA256 = 'f23ee58cc7c6da2ab4c41b7287c03e36530c33028787df019f9d4235d1838418'
RUNTIME_ARCHIVE_SIZE = 11881770
WARP_ARCHIVE_SHA256 = 'f7fbf8925d8daf98fc5024a0375c7f7a5b43857a83333804a391861971885f17'
WARP_ARCHIVE_SIZE = 10754767
WARPS = {
  'big_driving_warp_1344x760_tinygrad.pkl': ('f1689356ff8e516f87e3d75f6b53e66953a11ee5a97e859b4808c9a16bfe671b', 3677806),
  'big_driving_warp_1928x1208_tinygrad.pkl': ('56cc9690e0e9fb719323d2c6646c1305e8bc6bbdfdc807724a605a0d0a37554b', 7904366),
}

def directory(cache=None):
  return (cache or model_cache_dir()) / 'library' / KEY

def runtime(cache=None):
  return directory(cache) / 'runtime' / RUNTIME_REF

def warp_directory(cache=None):
  return directory(cache) / 'warps'

def model_file(key=KEY, cache=None):
  if key != KEY:
    raise ValueError('unknown sunnypilot model')
  return directory(cache) / MODEL_FILENAME

def digest(path):
  h = hashlib.sha256()
  with Path(path).open('rb') as stream:
    while chunk := stream.read(4 * 1024 * 1024):
      h.update(chunk)
  return h.hexdigest()

def catalog():
  return {KEY: {'name': MODEL_NAME, 'big': True, 'generation': 12, 'twenty': True, 'sha256': MODEL_SHA256,
                'source_key': KEY, 'filename': MODEL_FILENAME}}

def read_metadata(cache=None):
  root = directory(cache)
  library_root = (cache or model_cache_dir()) / 'library'
  if library_root.is_symlink() or root.is_symlink() or root.resolve().parent != library_root.absolute():
    raise ValueError('ETCW package must be inside the local model library')
  for filename in ('manifest.json', 'precompiled.json', MODEL_FILENAME, 'runtime.tar.gz', 'precompiled-runtime.tar.gz'):
    if (root / filename).is_symlink():
      raise ValueError(f'ETCW package file cannot be a symbolic link: {filename}')
  def read_json(filename):
    with (root / filename).open('rb') as stream:
      data = stream.read(MAX_MANIFEST_SIZE + 1)
    if len(data) > MAX_MANIFEST_SIZE:
      raise ValueError('ETCW package metadata is too large')
    value = json.loads(data)
    if not isinstance(value, dict):
      raise ValueError(f'Invalid ETCW metadata: {filename}')
    return value
  manifest = read_json('manifest.json')
  precompiled = read_json('precompiled.json')
  if (manifest.get('model_id') != MODEL_ID or manifest.get('filename') != MODEL_FILENAME or
      manifest.get('size') != MODEL_SIZE or manifest.get('sha256') != MODEL_SHA256 or
      manifest.get('name') != MODEL_NAME or manifest.get('big') is not True):
    raise ValueError('ETCW model manifest does not match the pinned model')
  runtime_meta = manifest.get('runtime', {})
  warp_meta = manifest.get('precompiled_runtime', {})
  if (runtime_meta.get('commit') != RUNTIME_REF or runtime_meta.get('sha256') != RUNTIME_ARCHIVE_SHA256 or
      runtime_meta.get('file') != 'runtime.tar.gz' or runtime_meta.get('size') != RUNTIME_ARCHIVE_SIZE):
    raise ValueError('ETCW tinygrad runtime pin is invalid')
  if (warp_meta.get('file') != 'precompiled-runtime.tar.gz' or
      warp_meta.get('sha256') != WARP_ARCHIVE_SHA256 or warp_meta.get('size') != WARP_ARCHIVE_SIZE):
    raise ValueError('ETCW camera warp bundle pin is invalid')
  if (precompiled.get('format') != 'sunnypilot-big-tinygrad-camera-warps' or
      precompiled.get('model_id') != MODEL_ID or precompiled.get('model_sha256') != MODEL_SHA256 or
      precompiled.get('model_size') != MODEL_SIZE or
      precompiled.get('runtime', {}).get('archive_sha256') != RUNTIME_ARCHIVE_SHA256 or
      precompiled.get('archive', {}).get('sha256') != WARP_ARCHIVE_SHA256):
    raise ValueError('ETCW runtime manifest does not match the pinned artifacts')
  for filename, size in ((MODEL_FILENAME, MODEL_SIZE), ('runtime.tar.gz', RUNTIME_ARCHIVE_SIZE),
                         ('precompiled-runtime.tar.gz', WARP_ARCHIVE_SIZE)):
    path = root / filename
    if path.is_symlink() or not path.is_file() or path.stat().st_size != size:
      raise ValueError(f'Missing or incomplete ETCW package file: {filename}')
  expected_warps = {entry['filename']: (entry['sha256'], entry['size']) for entry in precompiled.get('warps', [])}
  if expected_warps != WARPS:
    raise ValueError('ETCW camera warp manifest is invalid')
  return manifest, precompiled

def manifest(cache=None):
  pin, _ = read_metadata(cache)
  return BigModelManifest.from_dict({**pin, 'url': f'https://offline.invalid/{KEY}/{MODEL_FILENAME}'})

def identity(cache=None):
  _, metadata = read_metadata(cache)
  return [MODEL_ID, MODEL_SHA256, RUNTIME_ARCHIVE_SHA256, WARP_ARCHIVE_SHA256]

def _safe_extract(archive_path, destination, allowed_prefix=None, expected=None, strip_prefix=False):
  destination.mkdir(parents=True, exist_ok=True)
  with tarfile.open(archive_path, 'r:gz') as archive:
    members = archive.getmembers()
    if sum(member.size for member in members if member.isfile()) > 256 * 1024 * 1024:
      raise ValueError('ETCW archive expands beyond the permitted size')
    for member in members:
      if not member.isfile() and not member.isdir():
        raise ValueError('ETCW archive contains links or special files')
      raw = member.name.replace('\\', '/')
      parts = PurePosixPath(raw).parts
      if any(part in ('..', '') for part in parts):
        raise ValueError('ETCW archive has an unsafe path')
      clean = [part for part in parts if part not in ('.', '/')]
      if allowed_prefix and (not clean or clean[0] != allowed_prefix):
        continue
      if allowed_prefix and strip_prefix:
        clean = clean[1:]
      if not clean:
        continue
      relative = PurePosixPath(*clean)
      if len(clean) == 0 or any(part in ('..', '') for part in relative.parts):
        raise ValueError('ETCW archive has an unsafe path')
      target = destination.joinpath(*relative.parts)
      if not target.resolve().is_relative_to(destination.resolve()):
        raise ValueError('ETCW archive path escapes its destination')
      if member.isdir():
        target.mkdir(parents=True, exist_ok=True)
        continue
      if expected is not None and relative.name not in expected:
        raise ValueError(f'Unexpected ETCW archive file: {relative.name}')
      target.parent.mkdir(parents=True, exist_ok=True)
      src = archive.extractfile(member)
      if src is None:
        raise ValueError('ETCW archive member is unreadable')
      with src, target.open('wb') as dst:
        shutil.copyfileobj(src, dst)
  if expected is not None:
    for filename, (sha, size) in expected.items():
      path = destination / filename
      if not path.is_file() or path.stat().st_size != size or digest(path) != sha:
        raise ValueError(f'ETCW archive file failed verification: {filename}')

def install(cache=None):
  cache = cache or model_cache_dir()
  root = directory(cache)
  pin, _ = read_metadata(cache)
  model = root / MODEL_FILENAME
  runtime_archive = root / 'runtime.tar.gz'
  warp_archive = root / 'precompiled-runtime.tar.gz'
  for path, sha in ((model, MODEL_SHA256), (runtime_archive, RUNTIME_ARCHIVE_SHA256),
                    (warp_archive, WARP_ARCHIVE_SHA256)):
    if digest(path) != sha:
      raise ValueError(f'ETCW package SHA-256 mismatch: {path.name}')
  runtime_dir = runtime(cache)
  if runtime_dir.parent.is_symlink() or runtime_dir.is_symlink():
    raise ValueError('ETCW runtime path cannot contain symbolic links')
  # Rebuild from the archive whose hash was verified above. Presence alone
  # does not prove that an earlier extracted runtime still matches the pin.
  with tempfile.TemporaryDirectory(dir=root) as staging:
    stage = Path(staging) / 'runtime'
    _safe_extract(runtime_archive, stage, 'tinygrad')
    if not (stage / 'tinygrad' / '__init__.py').is_file():
      raise ValueError('ETCW runtime is missing tinygrad')
    runtime_dir.parent.mkdir(parents=True, exist_ok=True)
    if runtime_dir.exists():
      shutil.rmtree(runtime_dir)
    os.replace(stage, runtime_dir)
  warp_dir = warp_directory(cache)
  if warp_dir.is_symlink():
    raise ValueError('ETCW warp directory cannot be a symbolic link')
  if not all((warp_dir / name).is_file() and (warp_dir / name).stat().st_size == size and digest(warp_dir / name) == sha
             for name, (sha, size) in WARPS.items()):
    with tempfile.TemporaryDirectory(dir=root) as staging:
      stage = Path(staging) / 'warps'
      _safe_extract(warp_archive, stage, 'warps', WARPS, strip_prefix=True)
      if warp_dir.exists():
        shutil.rmtree(warp_dir)
      shutil.move(str(stage), str(warp_dir))
  return BigModelManifest.from_dict({**pin, 'url': f'https://offline.invalid/{KEY}/{MODEL_FILENAME}'})

def is_installed(cache=None):
  root = directory(cache)
  model = model_file(KEY, cache)
  cache_copy = model_path(manifest(cache), cache or model_cache_dir())
  return (model.is_file() and model.stat().st_size == MODEL_SIZE and
          cache_copy.is_file() and cache_copy.stat().st_size == MODEL_SIZE and
          not runtime(cache).parent.is_symlink() and not runtime(cache).is_symlink() and
          not (runtime(cache) / 'tinygrad').is_symlink() and
          not (runtime(cache) / 'tinygrad' / '__init__.py').is_symlink() and
          (runtime(cache) / 'tinygrad' / '__init__.py').is_file() and
          all((warp_directory(cache) / name).is_file() and (warp_directory(cache) / name).stat().st_size == size
              for name, (_, size) in WARPS.items()))
