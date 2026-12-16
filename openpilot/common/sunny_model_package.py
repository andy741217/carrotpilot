"""Verified offline packages for Chestnut models using sunnypilot tinygrad."""
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import tarfile
import tempfile

from openpilot.selfdrive.modeld.big_model import (MAX_MANIFEST_SIZE, BigModelManifest,
                                                  model_cache_dir, model_path)

BACKEND = 'sunnypilot-tinygrad-v1'
PRECOMPILED_FORMAT = 'sunnypilot-big-tinygrad-camera-warps'
LEGACY_KEY = 'etcw'
MODEL_KEY_RE = re.compile(r'^[A-Za-z0-9._-]{1,80}$')
SHA256_RE = re.compile(r'^[0-9a-f]{64}$')
COMMIT_RE = re.compile(r'^[0-9a-f]{40}$')
WARP_RE = re.compile(r'^big_driving_warp_([1-9][0-9]*)x([1-9][0-9]*)_tinygrad\.pkl$')
MAX_PACKAGE_FILE = 4 * 1024 * 1024 * 1024
MAX_RUNTIME_ARCHIVE = 128 * 1024 * 1024
MAX_WARP_ARCHIVE = 128 * 1024 * 1024
MAX_WARP_FILE = 64 * 1024 * 1024


def _cache(cache=None):
  return cache or model_cache_dir()


def directory(cache=None, key=LEGACY_KEY):
  if not isinstance(key, str) or not MODEL_KEY_RE.fullmatch(key) or key in ('.', '..'):
    raise ValueError('Invalid sunnypilot model package key')
  return _cache(cache) / 'library' / key


def runtime(key=LEGACY_KEY, cache=None):
  manifest, _ = read_metadata(cache, key)
  return directory(cache, key) / 'runtime' / manifest['runtime']['commit']


def warp_directory(key=LEGACY_KEY, cache=None):
  return directory(cache, key) / 'warps'


def model_file(key=LEGACY_KEY, cache=None):
  manifest, _ = read_metadata(cache, key)
  return directory(cache, key) / manifest['filename']


def warp_records(key=LEGACY_KEY, cache=None):
  _, precompiled = read_metadata(cache, key)
  return {entry['filename']: (entry['sha256'], entry['size']) for entry in precompiled['warps']}


def _check_preparation_allowed(allowed):
  if allowed is not None and not allowed():
    raise ValueError('Park before preparing a sunnypilot model')


def digest(path, allowed=None):
  h = hashlib.sha256()
  with Path(path).open('rb') as stream:
    while chunk := stream.read(4 * 1024 * 1024):
      _check_preparation_allowed(allowed)
      h.update(chunk)
  return h.hexdigest()


def _read_json(path):
  with Path(path).open('rb') as stream:
    data = stream.read(MAX_MANIFEST_SIZE + 1)
  if len(data) > MAX_MANIFEST_SIZE:
    raise ValueError('sunnypilot package metadata is too large')
  value = json.loads(data)
  if not isinstance(value, dict):
    raise ValueError(f'Invalid sunnypilot package metadata: {Path(path).name}')
  return value


def _hash_size(value, label, maximum):
  if not isinstance(value, dict):
    raise ValueError(f'Invalid sunnypilot {label} metadata')
  size, sha = value.get('size'), value.get('sha256')
  if type(size) is not int or not 0 < size <= maximum or not isinstance(sha, str) or not SHA256_RE.fullmatch(sha):
    raise ValueError(f'Invalid sunnypilot {label} size or SHA-256')
  return sha, size


def read_metadata(cache=None, key=LEGACY_KEY):
  root = directory(cache, key)
  library_root = _cache(cache) / 'library'
  if library_root.is_symlink() or root.is_symlink() or root.resolve().parent != library_root.absolute():
    raise ValueError('sunnypilot package must be inside the local model library')
  for filename in ('manifest.json', 'precompiled.json', 'runtime.tar.gz', 'precompiled-runtime.tar.gz'):
    if (root / filename).is_symlink():
      raise ValueError(f'sunnypilot package file cannot be a symbolic link: {filename}')

  manifest = _read_json(root / 'manifest.json')
  precompiled = _read_json(root / 'precompiled.json')
  model_id, filename = manifest.get('model_id'), manifest.get('filename')
  size, sha = manifest.get('size'), manifest.get('sha256')
  if (manifest.get('backend') != BACKEND and key != LEGACY_KEY) or manifest.get('required_backend') != 'USB+AMD:LLVM':
    raise ValueError('Package is not a supported sunnypilot Chestnut model')
  if (not isinstance(model_id, str) or not MODEL_KEY_RE.fullmatch(model_id) or
      not isinstance(filename, str) or not re.fullmatch(r'[A-Za-z0-9._-]+\.pkl', filename) or
      type(size) is not int or not 0 < size <= MAX_PACKAGE_FILE or
      not isinstance(sha, str) or not SHA256_RE.fullmatch(sha) or
      not isinstance(manifest.get('name'), str) or not 0 < len(manifest['name']) <= 80 or
      manifest.get('big') is not True or type(manifest.get('generation')) is not int or
      type(manifest.get('twenty')) is not bool):
    raise ValueError('Invalid sunnypilot model identity or driving-model metadata')
  if key == LEGACY_KEY and manifest.get('backend') not in (None, BACKEND):
    raise ValueError('Legacy ETCW package backend is invalid')

  runtime_meta = manifest.get('runtime')
  runtime_sha, runtime_size = _hash_size(runtime_meta, 'runtime archive', MAX_RUNTIME_ARCHIVE)
  runtime_commit = runtime_meta.get('commit')
  if (not isinstance(runtime_commit, str) or not COMMIT_RE.fullmatch(runtime_commit) or
      runtime_meta.get('file') != 'runtime.tar.gz'):
    raise ValueError('Invalid pinned sunnypilot tinygrad runtime')
  warp_meta = manifest.get('precompiled_runtime')
  warp_sha, warp_size = _hash_size(warp_meta, 'camera-warp archive', MAX_WARP_ARCHIVE)
  if warp_meta.get('file') != 'precompiled-runtime.tar.gz':
    raise ValueError('Invalid sunnypilot camera-warp archive')

  if (precompiled.get('format') != PRECOMPILED_FORMAT or precompiled.get('model_id') != model_id or
      precompiled.get('model_sha256') != sha or precompiled.get('model_size') != size or
      precompiled.get('runtime', {}).get('commit') != runtime_commit or
      precompiled.get('runtime', {}).get('archive_sha256') != runtime_sha or
      precompiled.get('archive', {}).get('sha256') != warp_sha):
    raise ValueError('sunnypilot runtime manifest does not match the model package')

  warps = precompiled.get('warps')
  if not isinstance(warps, list) or not warps:
    raise ValueError('sunnypilot camera-warp list is empty')
  expected_warps = {}
  for entry in warps:
    if not isinstance(entry, dict):
      raise ValueError('Invalid sunnypilot camera-warp entry')
    warp_name, warp_size_item = entry.get('filename'), entry.get('size')
    warp_hash = entry.get('sha256')
    if (not isinstance(warp_name, str) or not WARP_RE.fullmatch(warp_name) or
        type(warp_size_item) is not int or not 0 < warp_size_item <= MAX_WARP_FILE or
        not isinstance(warp_hash, str) or not SHA256_RE.fullmatch(warp_hash) or warp_name in expected_warps):
      raise ValueError('Invalid sunnypilot camera-warp identity')
    expected_warps[warp_name] = (warp_hash, warp_size_item)

  for package_file, expected_size in ((filename, size), ('runtime.tar.gz', runtime_size),
                                     ('precompiled-runtime.tar.gz', warp_size)):
    path = root / package_file
    if path.is_symlink() or not path.is_file() or path.stat().st_size != expected_size:
      raise ValueError(f'Missing or incomplete sunnypilot package file: {package_file}')
  if manifest.get('camera_view') is not None and not isinstance(manifest['camera_view'], dict):
    raise ValueError('Invalid sunnypilot camera-view metadata')
  speed_width = manifest.get('speed_width', 0)
  if type(speed_width) is not int or speed_width not in (0, 1, 162):
    raise ValueError('Invalid sunnypilot speed input width')
  return manifest, precompiled


def is_package(cache, key):
  try:
    read_metadata(cache, key)
    return True
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return False


def catalog(cache=None):
  root = _cache(cache) / 'library'
  entries = {}
  if not root.is_dir() or root.is_symlink():
    return entries
  for package_dir in sorted(root.iterdir()):
    if not package_dir.is_dir() or package_dir.is_symlink() or not MODEL_KEY_RE.fullmatch(package_dir.name):
      continue
    try:
      manifest, _ = read_metadata(cache, package_dir.name)
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
      continue
    entry = {'name': manifest['name'], 'big': manifest['big'], 'generation': manifest['generation'],
             'twenty': manifest['twenty'], 'sha256': manifest['sha256'], 'filename': manifest['filename'],
             'source_key': package_dir.name}
    if 'camera_view' in manifest:
      entry['camera_view'] = manifest['camera_view']
    if 'speed_width' in manifest:
      entry['speed_width'] = manifest['speed_width']
    entries[package_dir.name] = entry
  return entries


def manifest(cache=None, key=LEGACY_KEY):
  pin, _ = read_metadata(cache, key)
  base = f'https://offline.invalid/{key}/'
  return BigModelManifest.from_dict({**pin, 'url': base + pin['filename']})


def identity(cache=None, key=LEGACY_KEY):
  pin, _ = read_metadata(cache, key)
  return [key, pin['model_id'], pin['sha256'], pin['runtime']['commit'],
          pin['runtime']['sha256'], pin['precompiled_runtime']['sha256'], warp_records(key, cache)]


def _safe_extract(archive_path, destination, allowed_prefix=None, expected=None, strip_prefix=False, allowed=None):
  destination.mkdir(parents=True, exist_ok=True)
  with tarfile.open(archive_path, 'r:gz') as archive:
    members = archive.getmembers()
    if sum(member.size for member in members if member.isfile()) > 256 * 1024 * 1024:
      raise ValueError('sunnypilot archive expands beyond the permitted size')
    for member in members:
      _check_preparation_allowed(allowed)
      if not member.isfile() and not member.isdir():
        raise ValueError('sunnypilot archive contains links or special files')
      raw = member.name.replace('\\', '/')
      parts = PurePosixPath(raw).parts
      if any(part in ('..', '') for part in parts):
        raise ValueError('sunnypilot archive has an unsafe path')
      clean = [part for part in parts if part not in ('.', '/')]
      if allowed_prefix and (not clean or clean[0] != allowed_prefix):
        continue
      if allowed_prefix and strip_prefix:
        clean = clean[1:]
      if not clean:
        continue
      relative = PurePosixPath(*clean)
      if any(part in ('..', '') for part in relative.parts):
        raise ValueError('sunnypilot archive has an unsafe path')
      target = destination.joinpath(*relative.parts)
      if not target.resolve().is_relative_to(destination.resolve()):
        raise ValueError('sunnypilot archive path escapes its destination')
      if member.isdir():
        target.mkdir(parents=True, exist_ok=True)
        continue
      if expected is not None and relative.name not in expected:
        raise ValueError(f'Unexpected sunnypilot archive file: {relative.name}')
      target.parent.mkdir(parents=True, exist_ok=True)
      src = archive.extractfile(member)
      if src is None:
        raise ValueError('sunnypilot archive member is unreadable')
      with src, target.open('wb') as dst:
        shutil.copyfileobj(src, dst)
  if expected is not None:
    for filename, (sha, size) in expected.items():
      path = destination / filename
      if not path.is_file() or path.stat().st_size != size or digest(path, allowed) != sha:
        raise ValueError(f'sunnypilot archive file failed verification: {filename}')


def _verified_package(cache, key, allowed=None):
  cache = _cache(cache)
  pin, precompiled = read_metadata(cache, key)
  root = directory(cache, key)
  model = root / pin['filename']
  runtime_archive = root / 'runtime.tar.gz'
  warp_archive = root / 'precompiled-runtime.tar.gz'
  expected_model = (pin['sha256'], pin['size'])
  expected_runtime = (pin['runtime']['sha256'], pin['runtime']['size'])
  expected_warp = (pin['precompiled_runtime']['sha256'], pin['precompiled_runtime']['size'])
  for path, (sha, _) in ((model, expected_model), (runtime_archive, expected_runtime), (warp_archive, expected_warp)):
    _check_preparation_allowed(allowed)
    if digest(path, allowed) != sha:
      raise ValueError(f'sunnypilot package SHA-256 mismatch: {path.name}')
  return pin, precompiled, root, runtime_archive, warp_archive


def _unpack_runtime(archive, destination, allowed=None):
  _safe_extract(archive, destination, 'tinygrad', allowed=allowed)
  if not (destination / 'tinygrad' / '__init__.py').is_file():
    raise ValueError('sunnypilot runtime is missing tinygrad')


def prepare(cache, key, allowed):
  """Verify and unpack in a temporary directory before accepting a selection."""
  if allowed is None:
    raise ValueError('Park before preparing a sunnypilot model')
  _check_preparation_allowed(allowed)
  _, precompiled, root, runtime_archive, warp_archive = _verified_package(cache, key, allowed)
  warps = {entry['filename']: (entry['sha256'], entry['size']) for entry in precompiled['warps']}
  # Never replace files used by a running worker during selection.
  with tempfile.TemporaryDirectory(dir=root) as staging:
    stage = Path(staging)
    _unpack_runtime(runtime_archive, stage / 'runtime', allowed)
    _safe_extract(warp_archive, stage / 'warps', 'warps', warps, strip_prefix=True, allowed=allowed)
  _check_preparation_allowed(allowed)


def install(cache=None, key=LEGACY_KEY):
  cache = _cache(cache)
  pin, precompiled, root, runtime_archive, warp_archive = _verified_package(cache, key)

  runtime_dir = runtime(key, cache)
  if runtime_dir.parent.is_symlink() or runtime_dir.is_symlink():
    raise ValueError('sunnypilot runtime path cannot contain symbolic links')
  with tempfile.TemporaryDirectory(dir=root) as staging:
    stage = Path(staging) / 'runtime'
    _unpack_runtime(runtime_archive, stage)
    runtime_dir.parent.mkdir(parents=True, exist_ok=True)
    if runtime_dir.exists():
      shutil.rmtree(runtime_dir)
    os.replace(stage, runtime_dir)

  warps = {entry['filename']: (entry['sha256'], entry['size']) for entry in precompiled['warps']}
  warp_dir = warp_directory(key, cache)
  if warp_dir.is_symlink():
    raise ValueError('sunnypilot warp directory cannot be a symbolic link')
  if not all((warp_dir / name).is_file() and (warp_dir / name).stat().st_size == size and digest(warp_dir / name) == sha
             for name, (sha, size) in warps.items()):
    with tempfile.TemporaryDirectory(dir=root) as staging:
      stage = Path(staging) / 'warps'
      _safe_extract(warp_archive, stage, 'warps', warps, strip_prefix=True)
      if warp_dir.exists():
        shutil.rmtree(warp_dir)
      shutil.move(str(stage), str(warp_dir))
  return BigModelManifest.from_dict({**pin, 'url': f'https://offline.invalid/{key}/{pin["filename"]}'})


def is_installed(cache=None, key=LEGACY_KEY):
  try:
    pin, precompiled = read_metadata(cache, key)
    model = directory(cache, key) / pin['filename']
    cache_copy = model_path(manifest(cache, key), _cache(cache))
    runtime_dir = runtime(key, cache)
    warps = {entry['filename']: (entry['sha256'], entry['size']) for entry in precompiled['warps']}
    warp_dir = warp_directory(key, cache)
    return (not model.is_symlink() and model.is_file() and model.stat().st_size == pin['size'] and
            not cache_copy.is_symlink() and cache_copy.is_file() and cache_copy.stat().st_size == pin['size'] and
            not runtime_dir.parent.is_symlink() and not runtime_dir.is_symlink() and
            not (runtime_dir / 'tinygrad').is_symlink() and
            not (runtime_dir / 'tinygrad' / '__init__.py').is_symlink() and
            (runtime_dir / 'tinygrad' / '__init__.py').is_file() and
            not warp_dir.is_symlink() and
            all((warp_dir / name).is_file() and (warp_dir / name).stat().st_size == size
                for name, (_, size) in warps.items()))
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return False
