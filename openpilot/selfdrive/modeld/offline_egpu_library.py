"""Boot-pinned AMD eGPU packages installed by the device owner."""
import json
import os
from pathlib import Path
import shutil
import tempfile

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import big_model as bm

DEFAULT = 'springbock'


def _json(path):
  with path.open('rb') as stream:
    data = stream.read(bm.MAX_MANIFEST_SIZE + 1)
  if len(data) > bm.MAX_MANIFEST_SIZE:
    raise ValueError('Offline package manifest is too large')
  return json.loads(data)


def package(cache, key):
  """Return the pin, package metadata and local sources for one selection."""
  from openpilot.selfdrive.modeld import precompiled_model as pm

  if not isinstance(key, str) or not bm.MODEL_NAME_RE.fullmatch(key) or key in ('.', '..'):
    raise ValueError('Invalid offline model name')
  entries = catalog.catalog()
  if key == DEFAULT or key in entries:
    pin = bm.SPRINGBOCK_MODEL if key == DEFAULT else entries[key]['egpu']
    model = bm.BigModelManifest.from_dict(pin)
    root = cache / 'precompiled' / model.sha256
    metadata = Path(pm.__file__).with_name('springbock_precompiled.json') if key == DEFAULT else root / 'installed.json'
    sources = (bm.model_path(model, cache), root / 'runtime.tar.gz')
    name = 'Springbock' if key == DEFAULT else entries[key]['name']
  elif _is_sunny_package(cache, key):
    from openpilot.common import sunny_model_package as sunny
    pin, _ = sunny.read_metadata(cache, key)
    model = sunny.manifest(cache, key)
    root = sunny.directory(cache, key)
    sources = (root / model.filename, root / 'runtime.tar.gz', root / 'precompiled-runtime.tar.gz')
    value = {'backend': sunny.BACKEND, 'package_key': key,
             'model': {'size': model.size, 'sha256': model.sha256},
             'runtime': {'sha256': pin['runtime']['sha256']},
             'warp': {'sha256': pin['precompiled_runtime']['sha256']}}
    for path, size in zip(sources, (model.size, pin['runtime']['size'], pin['precompiled_runtime']['size']), strict=True):
      if path.is_symlink() or not path.is_file() or path.stat().st_size != size:
        raise ValueError(f'Missing or incomplete sunnypilot package file: {path.name}')
    return pin['name'], model, value, sources
  else:
    directory = cache / 'library' / key
    if directory.is_symlink() or directory.resolve().parent != (cache / 'library').absolute():
      raise ValueError('Offline package must be inside the local model library')
    base = f'https://offline.invalid/{key}/'
    pin = _json(directory / 'manifest.json')
    model = bm.BigModelManifest.from_dict({**pin, 'url': base + pin['filename']})
    metadata = directory / 'precompiled.json'
    sources = (directory / model.filename, directory / 'precompiled-runtime.tar.gz')
    name = pin.get('name') or model.model_id
    if not isinstance(name, str) or not 0 < len(name) <= 80:
      raise ValueError('Invalid offline model display name')

  if not model.precompiled_only:
    raise ValueError('Offline AMD models require a precompiled PKL')
  catalog_url = model.url.rsplit('/', 1)[0] + '/precompiled.json'
  value = _json(metadata)
  if not isinstance(value, dict):
    raise ValueError('Offline runtime manifest must be an object')
  # An offline package may have been exported from an HTTPS model server.
  for artifact, source in zip(('pickle', 'runtime'), sources, strict=True):
    value[artifact] = {**value[artifact], 'url': source.name}
  value = pm.validate_catalog(value, model.sha256, catalog_url)
  if value['pickle']['size'] != model.size:
    raise ValueError('Offline model size does not match its package')
  for path, record in zip(sources, (value['pickle'], value['runtime']), strict=True):
    if path.is_symlink() or not path.is_file() or path.stat().st_size != record['size']:
      raise ValueError(f'Missing or incomplete offline file: {path.name}')
  return name, model, value, sources


def _selected(cache):
  return catalog.read_json(cache / 'egpu-selection.json').get('selected', DEFAULT)


def _is_sunny_package(cache, key):
  from openpilot.common.sunny_model_package import BACKEND, LEGACY_KEY
  if key == LEGACY_KEY:
    return True
  try:
    return _json(cache / 'library' / key / 'manifest.json').get('backend') == BACKEND
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def boot_selection(cache):
  state = catalog.read_json(cache / 'egpu-boot-selection.json')
  return state if state.get('boot') == catalog.boot_id() else {}


def effective(cache):
  return boot_selection(cache).get('selected', DEFAULT)

def selected_backend(cache):
  state = boot_selection(cache)
  if not state:
    return None
  _, _, value, _ = boot_package(cache)
  return value.get('backend', 'carrot-precompiled')


def _identity(model, value):
  if value.get('backend') == 'sunnypilot-tinygrad-v1':
    return [value['package_key'], model.model_id, model.sha256, value['runtime']['sha256'], value['warp']['sha256']]
  return [model.model_id, model.sha256, model.url, value['runtime']['sha256']]


def boot_package(cache):
  state = boot_selection(cache)
  if not state:
    raise ValueError('Offline eGPU selection has not been frozen for this boot')
  if not state.get('identity'):
    raise ValueError(state.get('error', 'Offline package is unavailable'))
  result = package(cache, state['selected'])
  _, model, value, _ = result
  if _identity(model, value) != state['identity']:
    raise ValueError('Offline eGPU package changed after boot')
  return result


@catalog.synchronized
def freeze_boot(cache):
  path = cache / 'egpu-boot-selection.json'
  boot = catalog.boot_id()
  if catalog.read_json(path).get('boot') != boot:
    key = _selected(cache)
    state = {'boot': boot, 'selected': key}
    try:
      _, model, value, _ = package(cache, key)
      state['identity'] = _identity(model, value)
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
      state['error'] = str(exc)
    catalog.atomic_json(path, state)


@catalog.synchronized
def select(cache, key, can_prepare=None):
  _, _, value, _ = package(cache, key)
  if value.get('backend') == 'sunnypilot-tinygrad-v1':
    from openpilot.common import sunny_model_package as sunny
    sunny.prepare(cache, key, can_prepare)
  catalog.atomic_json(cache / 'egpu-selection.json', {'selected': key})


def status(cache):
  keys = [DEFAULT, *catalog.available()]
  incoming = cache / 'library'
  if incoming.is_dir() and not incoming.is_symlink():
    keys.extend(p.name for p in sorted(incoming.iterdir()) if p.is_dir() and p.name not in keys)
  models = []
  for key in keys:
    try:
      name, _, _, _ = package(cache, key)
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
      continue
    models.append({'id': key, 'name': name})
  return {'models': models, 'effective': effective(cache), 'selected': _selected(cache)}


def _install(source, target, record):
  if target.is_file() and not target.is_symlink() and target.stat().st_size == record['size'] and bm._sha256(target) == record['sha256']:
    return
  if source == target:
    raise ValueError(f'Offline file failed SHA-256 verification: {source.name}')
  target.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=target.parent) as staging:
    staged = Path(staging) / target.name
    shutil.copyfile(source, staged)
    if staged.stat().st_size != record['size'] or bm._sha256(staged) != record['sha256']:
      raise ValueError(f'Offline file failed SHA-256 verification: {source.name}')
    os.replace(staged, target)


def install(cache):
  from openpilot.selfdrive.modeld import precompiled_model as pm
  _, model, value, sources = boot_package(cache)
  if value.get('backend') == 'sunnypilot-tinygrad-v1':
    from openpilot.common import sunny_model_package as sunny
    key = boot_selection(cache)['selected']
    sunny.install(cache, key)
    destination = bm.model_path(model, cache)
    _install(sources[0], destination, value['model'])
    state = bm.read_state(cache)
    previous = state['active'] if state['active'] and state['active'].sha256 != model.sha256 else state['previous']
    bm._write_state(model, previous, cache)
    return model
  destination = bm.model_path(model, cache)
  root = cache / 'precompiled' / model.sha256
  _install(sources[0], destination, value['pickle'])
  _install(sources[1], root / 'runtime.tar.gz', value['runtime'])
  if pm.ensure_precompiled(model, cache, offline_catalog=value) is None:
    raise ValueError('Offline model was rejected and requires verification')
  state = bm.read_state(cache)
  previous = state['active'] if state['active'] and state['active'].sha256 != model.sha256 else state['previous']
  bm._write_state(model, previous, cache)
  return model
