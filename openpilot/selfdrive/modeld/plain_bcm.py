"""Restricted reader for the sunnypilot SPTGPLN1 BCM artifact.

The PlainJit implementation is adapted from sunnypilot's modeld_v2/helpers.py.
Copyright (c) 2021-, Haibin Wen, sunnypilot, and contributors.
Licensed under the MIT License. See the repository LICENSE.
"""
import bisect
import dataclasses
import inspect
import io
import itertools
import json
import math
import mmap
import pickle
import struct
from typing import Any

MAGIC = b"SPTGPLN1"
ALIGNMENT = 256
MAX_HEADER = 1024 * 1024
MAX_METADATA = 64 * 1024


class ArtifactMismatch(RuntimeError):
  pass


class _MetadataUnpickler(pickle.Unpickler):
  def find_class(self, module, name):
    raise pickle.UnpicklingError(f"Unexpected BCM metadata class: {module}.{name}")


def flatten(value):
  if isinstance(value, (tuple, list)):
    return [tensor for item in value for tensor in flatten(item)]
  return [] if value is None else [value]


def parse_header(data, file_size):
  if len(data) < 16 or bytes(data[:8]) != MAGIC:
    raise ValueError("invalid BCM plan magic")
  length = struct.unpack_from("<Q", data, 8)[0]
  if not 0 < length <= MAX_HEADER or len(data) < 16 + length:
    raise ValueError("invalid BCM plan header length")
  header_end = length + 16
  blob_start = (header_end + ALIGNMENT - 1) // ALIGNMENT * ALIGNMENT
  header = json.loads(bytes(data[16:header_end]))
  parts = header["parts"]
  if len(parts) != 1 or parts[0]["key"] != "run":
    raise ValueError("expected one BCM inference plan")
  part = parts[0]
  first, last = part["blob"]
  begin, end = header["extras"]
  if not (first == 0 <= begin < end <= last <= file_size - blob_start and end - begin <= MAX_METADATA):
    raise ValueError("invalid BCM plan sections")
  return part, blob_start, begin, end


def parse_metadata(raw, part):
  body = _MetadataUnpickler(io.BytesIO(raw)).load()
  specs = body["input_specs"]
  if tuple(specs["behavior_cond"][0]) != (1, 1) or specs["behavior_cond"][1:] != ("float32", "AMD"):
    raise ValueError("unexpected BCM conditioning input")
  if "behavior_cond" not in part["header"]["input_names"]:
    raise ValueError("BCM plan is missing its conditioning input")
  return body


def load_plain_bcm(path):
  with path.open("rb") as stream:
    data = memoryview(mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_COPY))
  part, start, begin, end = parse_header(data, len(data))
  body = parse_metadata(bytes(data[start + begin:start + end]), part)
  _, length = part["blob"]
  body["run"] = PlainJit(part["header"], data[start:start + length], verify=True)
  body["plain_bcm"] = True
  return body


def _dtype(text: str):
  from tinygrad.dtype import dtypes
  if text not in ("dtypes.f32", "dtypes.u8"):
    raise ValueError(f"unsupported BCM tensor dtype: {text}")
  return getattr(dtypes, text.removeprefix("dtypes."))


def _device(recorded: str, device_map: dict | None) -> str:
  from tinygrad import Device
  device_map = device_map or {}
  return Device.canonicalize(device_map.get(recorded, device_map.get(recorded.split(":", 1)[0], recorded)))


def _upload(buffer, data: memoryview, chunk: int = 16 << 20) -> None:
  from tinygrad.device import Buffer
  if not data:
    return
  source, chunk = Buffer("NPY", len(data), opaque=memoryview(bytearray(data)) if data.readonly else data), min(chunk, len(data))
  for offset in sorted({*range(0, len(data) - chunk, chunk), len(data) - chunk}):
    buffer.view(chunk, offset).ensure_allocated().copy_from(source.view(chunk, offset).ensure_allocated())


def _allocate_buffers(header: dict, blob: memoryview, device_map: dict | None, shared: dict) -> list:
  import numpy as np
  from tinygrad.device import Buffer
  written = {call["args"][i]["buffer"] for call in header["calls"] for i in (call["outs"] if call["kind"] == "program" else (0,))
             if "buffer" in call["args"][i]}
  entries = [(_device(entry["device"], device_map), blob[slice(*entry["init"])] if "init" in entry else None, entry) for entry in header["buffers"]]
  keys = [(device, entry["dtype"], np.frombuffer(data, np.uint8).ctypes.data, len(data)) if data and index not in written else object()
          for index, (device, data, entry) in enumerate(entries)]
  for device in {key[0] for key in keys if isinstance(key, tuple) and key not in shared}:
    if shared.setdefault(("mapped", device), Buffer(device, 1).ensure_allocated().get_storage().host is not None):
      continue
    spans = [(entry["init"], entry["nbytes"], key) for (_, _, entry), key in zip(entries, keys, strict=True)
             if isinstance(key, tuple) and key[0] == device and key not in shared]
    files = getattr(blob, "starts", [0])  # a part read from several files (frame_fusion's) is uploaded a block per file
    for _, group in itertools.groupby(sorted(spans, key=lambda span: span[0][0]), key=lambda span: bisect.bisect_right(files, span[0][0])):
      group = list(group)
      start, end = min(span[0] for span, _, _ in group), max(span[1] for span, _, _ in group)
      _upload(block := Buffer(device, end - start).ensure_allocated(), blob[start:end])
      shared |= {key: block.view(nbytes, span[0] - start).ensure_allocated() for span, nbytes, key in group}
  buffers = []
  for (device, data, entry), key in zip(entries, keys, strict=True):
    if key not in shared:
      shared[key] = Buffer(device, entry["nbytes"], initial_value=pickle.PickleBuffer(data) if data else None).ensure_allocated()
    buffers.append(shared[key])
  return buffers


def _fields(what, /, **values):  # a tinygrad dataclass built or replaced with the fields it has today: a dropped field is fine, a new required one is not
  known = {field.name for field in dataclasses.fields(what)}
  values = {name: value for name, value in values.items() if name in known}
  return what(**values) if isinstance(what, type) else dataclasses.replace(what, **values)


def _program_uop(call: dict, lib: bytes):
  from tinygrad.helpers import Target
  from tinygrad.uop.ops import KernelInfo, Ops, ProgramInfo, UOp
  parameters = []
  for name, compact_slot, dtype, shape in call["signature"]:
    parameter = UOp.param(call["globals"][compact_slot], _dtype(dtype), math.prod(shape))
    image = (shape[0], shape[1]) if len(shape) == 3 and shape[2] == 4 else None
    parameters.append(parameter.replace(arg=_fields(parameter.arg, name=name, image=image)))
  info = _fields(ProgramInfo, global_size=tuple(call["global_size"]), local_size=tuple(call["local_size"]), params=tuple(parameters),
                 globals=tuple(call["globals"]), outs=tuple(call["outs"]), ins=tuple(call["ins"]), target=_fields(Target, **call["target"]))
  return UOp(Ops.PROGRAM, src=(UOp(Ops.SINK, arg=KernelInfo(name=call["name"])), UOp(Ops.LINEAR, src=tuple(parameters)),
                               UOp(Ops.SOURCE, arg=""), UOp(Ops.BINARY, arg=lib)), arg=info)


def _input_tensors(kwargs: dict) -> list:  # in _prepare_jit_inputs' order
  from tinygrad import Tensor
  tensors = [t for _, t in sorted(kwargs.items()) if t.__class__ is Tensor]
  for value in kwargs.values():
    tensors += [t for t in (value.values() if isinstance(value, dict) else value if isinstance(value, (tuple, list)) else ())
                if t.__class__ is Tensor and not any(t is y for y in tensors)]
  return tensors


class _Jit:
  def __init__(self, captured, input_names: list, buffers: list):
    self.captured, self.input_names, self.buffers = captured, input_names, buffers

  def __call__(self, *args, **kwargs):
    import tinygrad.engine.jit as jit
    from tinygrad.uop.ops import Ops
    # same names, no variables: the binding is the tensors' own uops, without _prepare_jit_inputs' graph rewrites
    if not args and self.__dict__.get("_names") == sorted(kwargs):
      tensors = _input_tensors(kwargs)
      if all(t.uop.is_realized for t in tensors):
        return self.captured([t.uop.src[0] if t.uop.op is Ops.UNSHARD else t.uop for t in tensors], {})
    input_uops, var_vals, names, _ = jit._prepare_jit_inputs(args, kwargs)
    if names != self.input_names:
      raise ValueError(f"expected inputs {self.input_names}, got {names}")
    if not args and not var_vals:
      self._names = sorted(kwargs)
    return self.captured(input_uops, var_vals)


class PlainJit(_Jit):
  def __init__(self, header: dict, blob: memoryview, device_map: dict | None = None, verify: bool = True, shared: dict | None = None):
    import numpy as np
    import tinygrad.engine.jit as jit
    from tinygrad import Tensor
    from tinygrad.device import Buffer
    from tinygrad.dtype import dtypes
    from tinygrad.uop.ops import Ops, UOp

    inputs = {spec["slot"]: spec for spec in header["inputs"]}
    buffers = _allocate_buffers(header, blob, device_map, {} if shared is None else shared)
    bases = [UOp.from_buffer(buffer, _dtype(entry["dtype"])) for buffer, entry in zip(buffers, header["buffers"], strict=True)]

    def argument(described: dict):
      if "input" in described:
        spec = inputs[described["input"]]
        return UOp.param(described["input"], _dtype(spec["dtype"]), spec["numel"], _device(spec["device"], device_map))
      base, dtype, offset, nbytes = bases[described["buffer"]], _dtype(described["dtype"]), described["offset"], described["nbytes"]
      if offset == 0 and nbytes == header["buffers"][described["buffer"]]["nbytes"] and dtype == base.dtype:
        return base
      return (base if base.dtype.itemsize == 1 else base.bitcast(dtypes.uint8)).shrink(((offset, offset + nbytes),)).bitcast(dtype)

    calls = []
    for call in header["calls"]:
      arguments = [argument(described) for described in call["args"]]
      if call["kind"] == "program":
        calls.append(_program_uop(call, bytes(blob[slice(*call["lib"])])).call(*arguments))
      else:
        calls.append(arguments[0].store_call(arguments[1]))
    # allocate gpu buffers
    stand_ins = {slot: UOp.from_buffer(Buffer(_device(spec["device"], device_map), spec["numel"] * _dtype(spec["dtype"]).itemsize).ensure_allocated(),
                                       _dtype(spec["dtype"])) for slot, spec in inputs.items()}
    input_uops = tuple(stand_ins.get(slot, next(iter(stand_ins.values()), None)) for slot in range(max(stand_ins, default=-1) + 1))
    takes_inputs = "input_uops" in inspect.signature(jit.compile_linear).parameters
    compile_kwargs: dict[str, Any] = {"input_uops": input_uops} if takes_inputs else {}
    linear = jit.compile_linear(UOp(Ops.LINEAR, src=tuple(calls)), beam=0, cache=False, **compile_kwargs)

    returned = [Tensor(argument(t)).reshape(tuple(t["shape"])) for t in header["returns"]["tensors"]]
    ret = {"NoneType": None, "Tensor": returned[0] if returned else None, "tuple": tuple(returned), "list": returned}[header["returns"]["kind"]]
    captured_args: tuple[Any, ...] = (ret, linear, header["input_names"], []) if takes_inputs else (ret, linear, (), header["input_names"], [], {})
    captured = jit.CapturedJit(*captured_args)
    super().__init__(captured, header["input_names"], buffers)

    if not verify or not (check := header.get("check")):
      return
    def array(stored):
      return np.frombuffer(blob[slice(*stored["data"])], dtype=np.dtype(stored["dtype"])).reshape(stored["shape"]).copy()
    kwargs: dict = {}
    for path, stored, device in check["inputs"]:
      tensor = Tensor(array(stored), device=_device(device, device_map)).realize()
      kwargs[path[0]] = tensor if len(path) == 1 else {**kwargs.get(path[0], {}), path[1]: tensor}
    result = self(**kwargs)
    outputs = kwargs[check["output_container"]].values() if check["output_container"] else flatten(result)
    for index, (got, stored) in enumerate(zip([t.numpy() for t in outputs], check["outputs"], strict=True)):
      expected = array(stored)
      if got.shape != expected.shape or not np.allclose(got, expected, rtol=1e-3, atol=1e-3, equal_nan=True):
        raise ArtifactMismatch(f"output {index} differs from the compile-time reference frame; recompile the model")
