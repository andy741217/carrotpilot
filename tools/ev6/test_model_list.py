#!/usr/bin/env python3
"""Parallax in the C4's own model list: choosing it, choosing another model again, and which name the screen shows."""
import os
import unittest
from unittest import mock

from openpilot.cereal import custom
from openpilot.selfdrive.modeld.parallax import download
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.sunnypilot.models import helpers, manager

os.environ.setdefault("SCALE", "1")  # no display needed
try:
  import raylib_nb  # noqa: F401
  from openpilot.selfdrive.ui.sunnypilot import model_info
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import models as screen
except ImportError:
  model_info = screen = None

BIG = "ModelManager_ActiveBundleChestnut"


class Values(dict):
  """Params in memory"""
  def get(self, key, block=False, return_default=False):
    return super().get(key)

  def get_bool(self, key):
    return bool(super().get(key))

  def put(self, key, value, block=False):
    self[key] = value

  put_bool = put

  def remove(self, key):
    self.pop(key, None)


def bundle(ref, name, folder="big ones"):
  b = custom.ModelManagerSP.ModelBundle.new_message(ref=ref, internalName=name, displayName=name + " (2026)", runner="tinygrad",
                                                    minimumSelectorVersion=helpers.REQUIRED_JSON_VERSION)
  b.overrides = [{"key": "folder", "value": folder}]
  b.models = [{"artifact": {"fileName": ref + ".pkl", "downloadUri": {"uri": "https://x/" + ref, "sha256": "0" * 64}}}]
  return b


class Button:
  def __init__(self, text, value="", **kwargs):
    self.text, self.value = text, value

  def set_click_callback(self, click):
    self.click = click


@unittest.skipIf(screen is None, "no raylib")
class TestScreen(unittest.TestCase):
  def setUp(self):
    self.values = Values({BIG: bundle("etcw", "ETCW").to_dict(), "ParallaxModel": False})
    self.there, self.source, self.pushed = True, "chestnut", []
    state = mock.Mock(params=self.values, chestnut_present=True, chestnut_state=None)
    self.page = screen.ModelsLayoutMici.__new__(screen.ModelsLayoutMici)
    self.page.select_model_btn, self.page._pop_to_main, self.page._push_selection_view = None, mock.Mock(), self.pushed.append
    for patch in (mock.patch.object(download, "ready", lambda: self.there), mock.patch.object(model_info, "ui_state", state),
                  mock.patch.object(screen, "ui_state", state), mock.patch.object(screen, "BigButton", Button),
                  mock.patch.object(model_info, "active_source", lambda: self.source), mock.patch.object(screen, "active_source", lambda: self.source),
                  mock.patch.object(screen, "bundles_for_source", lambda source: [bundle("impala", "Impala")] if source == "chestnut" else [])):
      patch.start()
      self.addCleanup(patch.stop)

  def buttons(self, source="chestnut"):
    self.page._select_hardware(source)
    return self.pushed[-1]

  def test_choose_it_and_the_model_before_it_again(self):
    self.assertEqual(screen._model_info()[0], "etcw (2026)")
    first = self.buttons()[0]
    self.assertEqual((first.text, first.value), ("parallax v4.2.20", ""))
    self.values["ModelManager_DownloadRef"] = "impala"
    first.click()
    self.assertTrue(self.values["ParallaxModel"])
    self.assertNotIn("ModelManager_DownloadRef", self.values)
    self.assertIn(BIG, self.values)  # ETCW is still there for when it is switched off
    self.assertEqual(screen._model_info()[0], "parallax v4.2.20")
    self.assertEqual(self.buttons()[0].value, "active")
    self.values["ParallaxLongOnly"] = True
    self.assertEqual(screen._model_info()[0], "parallax v4.2.20 + springbock")
    self.values["ParallaxModel"] = False
    self.assertEqual(screen._model_info()[0], "etcw (2026)")

  def test_the_default_model_switches_it_off(self):
    self.values["ParallaxModel"] = True
    self.buttons()[1].click()
    self.assertEqual((self.values["ParallaxModel"], BIG in self.values), (False, False))

  def test_not_downloaded_yet(self):
    self.there, self.values["ParallaxModel"] = False, True
    for text, want in (("下載中 23%", "downloading 23%"), ("等待 Wi-Fi", "waiting for wi-fi"), ("下載失敗：空間不足", "download failed, trying again"),
                       ("核對中", "verifying"), (None, "not downloaded yet")):
      self.values["ParallaxDownload"] = text
      self.assertEqual(screen._model_info(), ("etcw (2026)", "parallax", want))  # ETCW still drives
      self.assertEqual(self.buttons()[0].value, want)

  def test_without_the_chestnut_the_small_default_drives(self):
    self.values["ParallaxModel"], self.source = True, "qcom"
    self.assertEqual(screen._model_info()[0], model_info.default_model_name("qcom").lower())

  def test_small_models_have_no_parallax(self):
    with mock.patch.object(screen, "bundles_for_source", lambda source: [bundle("s", "S")]):
      self.assertNotIn("parallax v4.2.20", [b.text for b in self.buttons("qcom")])

  def test_the_name_is_the_one_of_the_head(self):
    self.assertEqual(model_info.PARALLAX, "Parallax " + v4.NAME)


class TestManager(unittest.TestCase):
  def choose(self, source, fails=False):
    values = Values({"ParallaxModel": True, "ModelManager_DownloadRef": "x"})
    m = manager.ModelManagerSP.__new__(manager.ModelManagerSP)
    m.params, m.chestnut_present, m._report_status, m.active_bundle, m._download_ref = values, True, lambda: None, None, "x"

    async def artifact(*args):
      if fails:
        raise OSError
    m._process_artifact = artifact
    try:
      m.download(bundle("x", "X"), "/tmp", source)
    except OSError:
      pass
    return values["ParallaxModel"]

  def test_another_big_model_switches_it_off(self):
    self.assertFalse(self.choose("chestnut"))
    self.assertTrue(self.choose("qcom"))  # the manager fetches a small one by itself
    self.assertTrue(self.choose("chestnut", fails=True))

  def test_no_list_keeps_the_chosen_model(self):
    own = {"ref": "etcw"}
    for catalog, kept in (([bundle("etcw", "ETCW")], True), ([], True), ([bundle("etcw", "ETCW"), bundle("other", "O")], False)):
      helpers._LAST_VALIDATED_RAW.clear()
      values = Values({BIG: bundle("impala", "Impala").to_dict()})
      with (mock.patch.object(helpers, "bundled_models", lambda source: [own] if source == "chestnut" else []),
            mock.patch.object(helpers, "_bundle_is_valid_locally", lambda b: True)):
        helpers.validate_active_bundles(values, {"qcom": [], "chestnut": catalog})
      self.assertEqual(BIG in values, kept)


if __name__ == "__main__":
  unittest.main()
