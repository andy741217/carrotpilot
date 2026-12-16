import sys
import types
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[4]
CLUSTER = Path(__file__).resolve().parents[1] / "cluster"
for path in (str(REPO), str(REPO / "opendbc_repo"), str(CLUSTER)):
  if path not in sys.path:
    sys.path.insert(0, path)


class _DummyRL(types.ModuleType):
  def __getattr__(self, name):
    class Any:
      def __call__(self, *args, **kwargs):
        return Any()
      def __getattr__(self, item):
        return Any()
      def __iter__(self):
        return iter(())
      def __bool__(self):
        return False
      def __int__(self):
        return 0
    return Any()


if "pyray" not in sys.modules:
  fake = _DummyRL("pyray")
  fake.WHITE = (255, 255, 255, 255)
  fake.ffi = types.SimpleNamespace()
  sys.modules["pyray"] = fake

import cluster_renderer as cr  # noqa: E402
from cluster_display import CLUSTER_LANGUAGE_KO  # noqa: E402
from ev6_hud_live import build_state, standby_state  # noqa: E402


def _renderer():
  renderer = object.__new__(cr.ClusterUiRenderer)
  renderer.language = CLUSTER_LANGUAGE_KO
  renderer.is_metric = True
  return renderer


@pytest.mark.parametrize("onroad,gear,expected", [(True, "P", True), (True, "D", False), (True, "R", False), (False, "P", False)])
def test_park_screen_selection(monkeypatch, tmp_path, onroad, gear, expected):
  monkeypatch.setattr(cr, "EV6_PARK_SCREEN_OFF_FLAG", str(tmp_path / "off"))
  state = replace(standby_state(), onroad=onroad, gear_text=gear)
  assert _renderer()._ev6_park_screen_active(state) is expected


@pytest.mark.parametrize("onroad,gear,expected", [(True, "R", True), (True, "D", False), (True, "P", False), (False, "R", False)])
def test_reverse_screen_selection(monkeypatch, tmp_path, onroad, gear, expected):
  monkeypatch.setattr(cr, "EV6_REVERSE_SCREEN_OFF_FLAG", str(tmp_path / "off"))
  state = replace(standby_state(), onroad=onroad, gear_text=gear)
  assert _renderer()._ev6_reverse_screen_active(state) is expected


def test_reverse_reference_bends_with_steering():
  straight = cr.ClusterUiRenderer.ev6_reverse_path(0.0)
  left = cr.ClusterUiRenderer.ev6_reverse_path(160.0)
  right = cr.ClusterUiRenderer.ev6_reverse_path(-160.0)
  assert all(point[0] == 0.0 for point in straight)
  assert left[-1][0] < 0.0 < right[-1][0]
  assert left[-1][0] == pytest.approx(-right[-1][0])


def test_weather_and_dust_grades():
  assert cr.ev6_weather_kind(0)[0] == "clear"
  assert cr.ev6_weather_kind(61)[0] == "rain"
  assert cr.ev6_dust_grade(15, 10) == 0
  assert cr.ev6_dust_grade(80, 40) == 2


def test_build_state_from_sunnypilot_messages():
  cs = SimpleNamespace(vEgo=10.0, aEgo=-0.5, gearShifter="drive", steeringAngleDeg=2.0, leftBlinker=False,
                       rightBlinker=True, leftBlindspot=False, rightBlindspot=True, standstill=False,
                       fuelGauge=0.8, cruiseState=SimpleNamespace(enabled=True, available=True, speed=15.0),
                       tpms=SimpleNamespace(fl=36.0, fr=36.5, rl=37.0, rr=37.0))
  model = SimpleNamespace(position=SimpleNamespace(x=[0, 10, 20, 40], y=[0, 0.1, 0.2, 0.5]),
                          laneLines=[SimpleNamespace(y=[0.0]), SimpleNamespace(y=[1.8]), SimpleNamespace(y=[-1.8])])
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=20.0, yRel=0.1, vRel=-1.0, radarTrackId=5),
                          leadTwo=SimpleNamespace(present=False))
  rt = SimpleNamespace(points=[
    SimpleNamespace(dRel=20.0, yRel=0.1, vRel=-1.0, radarSource="frontRadar", yvRel=0.0, aRel=-0.1),
    SimpleNamespace(dRel=5.0, yRel=2.0, vRel=0.0, radarSource="corner180", yvRel=0.0, aRel=0.0),
  ])

  class SM(dict):
    pass

  class P:
    def get_int(self, key):
      return 4 if key == "ClusterHudRadarInfo" else 0
    def get_bool(self, key):
      return key == "IsOnroad"

  sm = SM(carState=cs, carParams=SimpleNamespace(carFingerprint="KIA_EV6"), modelV2=model, radarState=radar,
          radarTracks=rt, carControl=SimpleNamespace(latActive=True),
          selfdriveState=SimpleNamespace(alertText1="", alertText2=""))
  state = build_state(sm, P())
  assert state.onroad
  assert state.gear_text == "D"
  assert state.car_fingerprint == "KIA_EV6"
  assert state.speed_kph == pytest.approx(36.0)
  assert state.energy_gauge_label == "battery"
  assert len(state.model_path) == 4
  assert len(state.detected_vehicles) == 1
  assert [p.source for p in state.radar_points] == ["radarPoint", "cornerRadar"]
