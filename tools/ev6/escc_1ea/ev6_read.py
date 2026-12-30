"""EV6 CAN-FD display and object studies. Offline by default. No CAN transmit API."""

import argparse
import binascii
import csv
import gzip
import time
from collections import Counter, defaultdict
from contextlib import ExitStack, closing
from pathlib import Path

# DBC @0 DETECT and front lateral fields fit one byte each.
# Each tuple stores start bits in the *little-endian integer* representation.
SLOTS = {"LF": (72, 46, 11, 64, 7), "RF": (96, 75, 11, 88, 7), "LR": (160, 139, 8, 152, 6), "RR": (184, 163, 8, 172, 6)}
BANKS = {*range(0x241, 0x250), *range(0x279, 0x288)}
SIZES = {0x1EA: 32, 0x1E0: 16, 0x1BA: 24, 0x1A0: 32, **dict.fromkeys(BANKS, 24)}
XOR = {16: 0x041D, 24: 0x819D, 32: 0x9F5B}
DLC = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def check(a, d):
  return len(d) == SIZES[a] and (binascii.crc_hqx(d[2:] + a.to_bytes(2, "little"), 0) ^ XOR[len(d)]) == int.from_bytes(d[:2], "little")


def display(d):
  n = int.from_bytes(d, "little")
  for name, (status, x, nx, y, ny) in SLOTS.items():
    det = n >> status & 7
    dist = (n >> x & ((1 << nx) - 1)) / 10
    lat = (n >> y & ((1 << ny) - 1)) / 10
    yield name, det, dist, lat


def obj(d):
  n = int.from_bytes(d, "little")

  def signed(start, size):
    sign = 1 << (size - 1)
    return (((n >> start & (sign * 2 - 1)) ^ sign) - sign) / 10

  return n >> 24 & 63, signed(64, 12), signed(76, 11), signed(87, 11), signed(98, 10)


def rlog(path, schema):
  if schema:
    import capnp

    event = capnp.load(str(Path(schema).resolve())).Event
  else:
    from openpilot.cereal import log

    event = log.Event
  if path.suffix == ".zst":
    import zstandard

    with path.open("rb") as f, zstandard.ZstdDecompressor().stream_reader(f) as r:
      data = r.read()
  else:
    data = path.read_bytes()
  start = None
  for e in event.read_multiple_bytes(data):
    if start is None:
      start = e.logMonoTime
    kind = e.which()
    if kind in ("can", "sendcan") and e.valid:
      for f in getattr(e, kind):
        # Exclude Panda TX receipts, rejected frames, and other devices.
        if f.src in (0, 1, 2) and f.address in SIZES:
          yield (e.logMonoTime - start) / 1e9, kind, f.src, f.address, bytes(f.dat)


def from_csv(path):
  opener = gzip.open if path.suffix == ".gz" else open
  with opener(path, "rt", encoding="utf-8-sig", newline="") as f:
    for row in csv.DictReader(f):
      src = row["source"]
      if src not in ("can", "sendcan", "red_usb", "passive"):
        raise ValueError("Use can, sendcan, red_usb or passive as source")
      yield float(row["t_s"]), src, int(row["bus"]), int(row["id"], 0), bytes.fromhex(row["data"])


def unpack(buf):
  # Panda CANPacket_t, opendbc 77d95654 and panda 4bebb8fa.
  out, i = [], 0
  while len(buf) - i >= 6:
    end = i + 6 + DLC[buf[i] >> 4]
    if end > len(buf):
      break
    chk = 0
    for b in buf[i:end]:
      chk ^= b
    if chk:
      raise ValueError("USB packet framing/checksum error. Stopped without resetting the device.")
    word = int.from_bytes(buf[i + 1 : i + 5], "little")
    bus = buf[i] >> 1 & 7
    if word & 7 == 0 and bus <= 2:  # standard RX only, no echoes or rejections
      out.append((bus, word >> 3, buf[i + 6 : end]))
    i = end
  return out, buf[i:]


def read_usb(handle, seconds, usb_timeout):
  # IN transfers only. Do not instantiate Panda(), which changes device settings.
  def read(req, size):
    return bytes(handle.controlRead(0xC0, req, 0, 0, size, timeout=1000))

  if read(0xC1, 1) != b"\x07":
    raise ValueError("Expected an external red Panda")
  versions = read(0xDD, 8)
  if len(versions) != 8 or versions[4:] != bytes.fromhex("b960e483"):
    raise ValueError("Unexpected CAN packet version")

  def overflow():
    if versions[:4] == bytes.fromhex("faa039d8"):
      data = read(0xD2, 64)
      if len(data) >= 32:
        return int.from_bytes(data[20:24], "little")

  start, tail = time.monotonic(), b""
  first = None
  while time.monotonic() - start < seconds + 2:
    try:
      chunk = handle.bulkRead(0x81, 16384, timeout=200)
    except usb_timeout as exc:
      chunk = getattr(exc, "received", b"")
    now = time.monotonic()
    if not chunk:
      time.sleep(0.001)
      continue
    frames, tail = unpack(tail + bytes(chunk))
    if now - start < 2:  # skip startup backlog, never clear device queues
      continue
    if first is None:
      first = (now, overflow())
    for bus, a, d in frames:
      if a in SIZES:
        yield now - start - 2, "red_usb", bus, a, d
  if first is None:
    raise ValueError("No USB frames received after warm-up")
  last = overflow()
  if first[1] is not None and last is not None:
    print("Panda RX overflows during capture:", (last - first[1]) % 2**32)
  else:
    print("RX overflow status unavailable")
  if tail:
    print("Incomplete final packet excluded")


def usb(seconds):
  import usb1

  with usb1.USBContext() as ctx:
    devices = [d for d in ctx.getDeviceList(skip_on_error=True) if d.getVendorID() in (0xBBAA, 0x3801) and d.getProductID() == 0xDDCC]
    if len(devices) != 1:
      raise ValueError("Expected exactly one normal-mode USB Panda on the independent logging computer")
    with closing(devices[0].open()) as h:
      h.claimInterface(0)
      try:
        yield from read_usb(h, seconds, usb1.USBErrorTimeout)
      finally:
        h.releaseInterface(0)


def analyze(rows, directory):
  directory.mkdir(parents=True, exist_ok=False)
  stats, last_counter = defaultdict(Counter), {}
  first, changes = {}, defaultdict(int)
  with ExitStack() as stack:

    def table(name, cols):
      f = stack.enter_context(gzip.open(directory / (name + ".csv.gz"), "xt", newline="", encoding="utf-8"))
      w = csv.writer(f)
      w.writerow(cols)
      return w.writerow

    raw = table("frames", ["t_s", "source", "bus", "id", "data", "crc_ok"])
    labels = ["t_s", "source", "bus", "counter"]
    icons = table("display", labels + [name + "_" + field for name in SLOTS for field in ("detect", "dist_m", "lat_m")])
    objects = table("objects", labels + ["id", "object_id", "x_m", "y_m", "vx_mps", "vy_mps"])
    context = table("context", labels + ["id", "HDA_control", "HDA_option", "BCW_L", "BCW_R", "ACC_mode", "HUD_lead", "ACC_dist_code_m"])
    for t, src, bus, a, d in rows:
      if a not in SIZES or bus not in (0, 1, 2):
        continue
      st = stats[src, bus, a]
      st["seen"] += 1
      if len(d) != SIZES[a]:
        st["other_length"] += 1
        continue
      ok = check(a, d)
      raw([f"{t:.6f}", src, bus, hex(a), d.hex(), int(ok)])
      if not ok:
        st["bad_crc"] += 1
        continue
      st["good"] += 1
      base = [f"{t:.6f}", src, bus, d[2]]
      header = base + [hex(a)]
      if a == 0x1EA:
        key = (src, bus)
        if key in last_counter and (d[2] - last_counter[key]) % 256 != 1:
          st["counter_breaks"] += 1
        last_counter[key] = d[2]
        n = int.from_bytes(d[3:], "little")
        changes[key] |= n ^ first.setdefault(key, n)
        vals = []
        active = False
        for name, det, dist, lat in display(d):
          visible = det in (1, 2, 3)
          st[name] += visible
          active |= visible
          vals.extend([det, dist if visible else "", lat if visible else ""])
        st["visible"] += active
        icons(base + vals)
      elif a in BANKS:
        point = obj(d)
        if point[1] < 204.0:  # same empty-slot cutoff as the fork
          st["nonempty"] += 1
          objects(header + list(point))
      elif a == 0x1BA:
        context(header + ["", "", d[3] >> 6, d[4] & 3, "", "", ""])
      elif a == 0x1E0:
        context(header + [d[3] >> 6, d[3] & 7, "", "", "", "", ""])
      elif a == 0x1A0:
        n = int.from_bytes(d, "little")
        context(header + ["", "", "", "", n >> 68 & 7, n >> 108 & 7, (n >> 24 & 2047) / 10])
  names = "seen good other_length bad_crc nonempty visible LF RF LR RR counter_breaks".split()
  with (directory / "summary.csv").open("x", encoding="utf-8-sig", newline="") as f:
    w = csv.writer(f)
    w.writerow(["source", "bus", "id", *names, "changed_1ea_bits_lsb0_excluding_crc_counter"])
    for (src, bus, a), st in sorted(stats.items()):
      mask = changes[src, bus] if a == 0x1EA else 0
      bits = " ".join(str(i + 24) for i in range(mask.bit_length()) if mask >> i & 1)
      w.writerow([src, bus, hex(a), *(st[k] for k in names), bits])
      if a == 0x1EA:
        print(src, "bus", bus, "0x1EA", dict(st))
  if not any(a == 0x1EA and st["good"] for (_, _, a), st in stats.items()):
    print("No valid 0x1EA in the selected input. Check coverage, bus, length and CRC.")
  return stats


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument("mode", choices=["csv", "rlog", "usb"])
  p.add_argument("input", nargs="?", type=Path)
  p.add_argument("--out", type=Path)
  p.add_argument("--schema", help="Local compatible log.capnp for offline rlog analysis")
  p.add_argument("--seconds", type=int, default=60)
  args = p.parse_args()
  if args.mode == "usb":
    if args.input or not 1 <= args.seconds <= 3600:
      p.error("USB requires no input file and 1 to 3600 seconds")
    rows = usb(args.seconds)
  else:
    if not args.input or not args.input.is_file():
      p.error("Select one existing input file")
    rows = from_csv(args.input) if args.mode == "csv" else rlog(args.input, args.schema)
  dest = args.out or Path(time.strftime("EV6_%Y%m%d_%H%M%S"))
  print("Output:", dest)
  try:
    analyze(rows, dest)
  except Exception as e:
    p.exit(1, f"Stopped. Output may be incomplete. {e}\n")


if __name__ == "__main__":
  main()
