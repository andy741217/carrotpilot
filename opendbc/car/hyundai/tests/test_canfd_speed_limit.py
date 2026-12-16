from types import SimpleNamespace as NS

from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP


def test_canfd_speed_limit_bus():
  def parser(value):
    return NS(vl={"FR_CMR_02_100ms": {"ISLW_SpdCluMainDis": value}})

  cp = NS(flags=HyundaiFlags.CANFD, carFingerprint=CAR.KIA_EV6)
  sp = NS(flags=HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE)
  state = CarStateExt(cp, sp)
  assert state.update_speed_limit(parser(60), None) == 60
  assert state.update_speed_limit(parser(255), None) == 0

  cp.carFingerprint = CAR.HYUNDAI_IONIQ_5
  assert state.update_speed_limit(None, parser(70)) == 70
  cp.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG
  assert state.update_speed_limit(parser(80), None) == 80
  sp.flags = 0
  assert state.update_speed_limit(None, None) == 0
