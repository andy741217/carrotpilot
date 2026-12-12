import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32
EV6_FRONT_RADAR_ADDRESSES = range(0x210, 0x220)

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

    self.ev6_front_radar = bool(CP.openpilotLongitudinalControl and CP.flags & HyundaiFlags.EV6_FRONT_RADAR)
    if self.ev6_front_radar:
      self.rcp = CANParser("hyundai_ev6_front_radar", [(addr, 20) for addr in EV6_FRONT_RADAR_ADDRESSES], CanBus(CP).ACAN)
      self.trigger_msg = EV6_FRONT_RADAR_ADDRESSES[-1]
    elif self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.ev6_front_radar:
      if ret.errors.canError:
        return ret
      trigger_time = rcp.ts_nanos[self.trigger_msg]["VALID_CNT1"]
      points = []
      for slot in (1, 2):
        for i, addr in enumerate(EV6_FRONT_RADAR_ADDRESSES):
          if addr not in updated_messages or not 0 <= trigger_time - rcp.ts_nanos[addr]["VALID_CNT1"] <= 50_000_000:
            continue
          track = rcp.vl[addr]
          if track[f"VALID_CNT{slot}"] > 10 and track[f"LONG_DIST{slot}"] > 0:
            point = structs.RadarData.RadarPoint()
            point.trackId = 32 + (slot - 1) * len(EV6_FRONT_RADAR_ADDRESSES) + i
            point.dRel = track[f"LONG_DIST{slot}"]
            point.yRel = track[f"LAT_DIST{slot}"]
            point.vRel = track[f"REL_SPEED{slot}"]
            points.append(point)
      ret.points = points
      return ret

    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret
