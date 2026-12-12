"""Inspect the EV6 CAN-FD harness in a local rlog without opening a CAN device."""
import argparse
from collections import Counter
import json
from pathlib import Path

import capnp
import zstandard

from opendbc.can import CANParser
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.ev6_adrv import ADRV_CLUSTER_ADDRESS, ADRV_CLUSTER_LENGTH, apply_lane_curvature
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from openpilot.cereal import log


def inspect(path: Path) -> dict:
  with path.open('rb') as stream, zstandard.ZstdDecompressor().stream_reader(stream) as reader:
    data = reader.read()

  counts = Counter()
  adrv_counts = Counter()
  adrv_templates = []
  packets = []
  unknown_events = can_events = 0
  for event in log.Event.read_multiple_bytes(data):
    try:
      service = event.which()
    except capnp.KjException:
      # Fork-specific payload types can be absent from the sunnypilot schema.
      unknown_events += 1
      continue
    if service == 'sendcan' and event.valid:
      for frame in event.sendcan:
        if frame.address == ADRV_CLUSTER_ADDRESS and len(frame.dat) == ADRV_CLUSTER_LENGTH:
          adrv_counts['host_tx', frame.src] += 1
    if service != 'can' or not event.valid:
      continue
    can_events += 1
    received = []
    for frame in event.can:
      if frame.address == ADRV_CLUSTER_ADDRESS and len(frame.dat) == ADRV_CLUSTER_LENGTH:
        data_bytes = bytearray(frame.dat)
        adrv_counts['recorded_can', frame.src] += 1
        if int.from_bytes(data_bytes[:2], 'little') != hkg_can_fd_checksum(frame.address, None, data_bytes):
          adrv_counts['checksum_mismatch', frame.src] += 1
        elif 0 <= frame.src <= 2:
          adrv_templates.append((frame.src, bytes(frame.dat)))
      # Exclude forwarded frames and TX echoes from the receive fingerprint.
      if 0 <= frame.src <= 2:
        counts[frame.src, frame.address, len(frame.dat)] += 1
        received.append(CanData(frame.address, bytes(frame.dat), frame.src))
    packets.append((event.logMonoTime, received))

  if not counts:
    raise ValueError('No valid received frames on buses 0–2')

  fingerprint: dict[int, dict[int, int]] = {0: {}, 1: {}, 2: {}}
  for (bus, address, length), count in counts.most_common():
    if count >= 10:
      fingerprint[bus].setdefault(address, length)

  cases = []
  radar_replay = None
  for alpha_long in (False, True):
    cp = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], alpha_long, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.KIA_EV6, fingerprint, [], alpha_long, False, False)
    buses = CanBus(cp)
    if cp.flags & HyundaiFlags.EV6_FRONT_RADAR:
      radar = CarInterface.RadarInterface(cp, cp_sp)
      radar_replay = {'cycles': 0, 'points': 0, 'can_errors': 0}
      for packet in packets:
        result = radar.update([packet])
        if result is not None:
          radar_replay['cycles'] += 1
          radar_replay['points'] += len(result.points)
          radar_replay['can_errors'] += int(result.errors.canError)
    cases.append({
      'requested_openpilot_longitudinal': alpha_long,
      'openpilot_longitudinal': cp.openpilotLongitudinalControl,
      'radar_unavailable': cp.radarUnavailable,
      'camera_scc': bool(cp.flags & HyundaiFlags.CANFD_CAMERA_SCC),
      'sunnypilot_ccnc': bool(cp_sp.flags & HyundaiFlagsSP.CCNC),
      'lka_steering': bool(cp.flags & HyundaiFlags.CANFD_LKA_STEER_MSG),
      'buses': {'ecan': buses.ECAN, 'acan': buses.ACAN, 'camera': buses.CAM},
      'safety': [{'model': str(config.safetyModel), 'param': config.safetyParam} for config in cp.safetyConfigs],
    })
  relevant = (0x50, 0x110, 0x12a, 0x1a0, 0x161, 0x162, 0x165, 0x16a, 0x1ea, 0x1cf, 0x1aa, 0x3c1)
  acan = cases[0]['buses']['acan']
  group1_counts = {hex(address): counts[acan, address, 32] for address in range(0x210, 0x220)}
  camera = cases[0]['buses']['camera']
  adrv_replay = Counter()
  for bus, template in adrv_templates:
    if bus != camera:
      continue
    adrv_replay['templates'] += 1
    for angle, fields in ((-18.0, 0x15), (0.0, 0), (18.0, 6)):
      payload = apply_lane_curvature(template, angle)
      if (payload[2:26] != template[2:26] or payload[27:] != template[27:]
          or payload[26] & 0xe0 != template[26] & 0xe0 or payload[26] & 0x1f != fields):
        raise ValueError('EV6 ADRV curvature encoding changed fields outside its mask')
      if int.from_bytes(payload[:2], 'little') != hkg_can_fd_checksum(ADRV_CLUSTER_ADDRESS, None, bytearray(payload)):
        raise ValueError('Invalid EV6 ADRV replay checksum')
      adrv_replay['verified_payloads'] += 1

  corner_addresses = range(0x180, 0x185)
  corner_counts = Counter()
  if all(counts[acan, address, 32] for address in corner_addresses):
    corner = CANParser("hyundai_ev6_corner_radar", [(address, 33) for address in corner_addresses], acan)
    for packet in packets:
      for address in corner.update([packet]):
        if address not in corner_addresses:
          continue
        corner_counts['decoded_frames'] += 1
        for slot in (1, 2):
          signals = corner.vl[address]
          prefix = f"SLOT{slot}_"
          if signals[prefix + 'QUAL_LEVEL'] > 0:
            corner_counts['slots_with_quality'] += 1
  return {
    'adrv_curvature_replay': dict(adrv_replay),
    'adrv_0x1ea': [{'source': source, 'bus': bus, 'frames': count}
                   for (source, bus), count in sorted(adrv_counts.items())],
    'corner_radar_replay': dict(corner_counts),
    'corner_radar_frames': [{'bus': bus, 'address': hex(address), 'length': length, 'count': count}
                            for (bus, address, length), count in sorted(counts.items()) if 0x180 <= address <= 0x184],
    'front_radar': {
      'replay': radar_replay,
      'group1_bus': acan,
      'group1_32_byte_frames_by_address': group1_counts,
      'legacy_track_frames': sum(count for (_, address, _), count in counts.items() if 0x500 <= address <= 0x51f),
    },
    'received_can_events': can_events,
    'events_unknown_to_schema': unknown_events,
    'observed_frames': [{'bus': bus, 'address': hex(address), 'length': length, 'count': count}
                        for (bus, address, length), count in sorted(counts.items()) if address in relevant],
    'sunnypilot_parameters': cases,
  }


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog', type=Path, help='Local rlog.zst captured with an EV6')
  args = parser.parse_args()
  print(json.dumps(inspect(args.rlog), indent=2))
