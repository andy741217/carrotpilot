#!/usr/bin/env python3
"""The C4's own model list: which name the screen shows, going back to the default, and that a chosen model stays."""
import os
import unittest
from unittest import mock

from openpilot.cereal import custom
from openpilot.sunnypilot.models import helpers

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
    self.values = Values({BIG: bundle("etcw", "ETCW").to_dict()})
    self.source, self.pushed = "chestnut", []
    state = mock.Mock(params=self.values, chestnut_present=True, chestnut_state=None)
    self.page = screen.ModelsLayoutMici.__new__(screen.ModelsLayoutMici)
    self.page.select_model_btn, self.page._pop_to_main, self.page._push_selection_view = None, mock.Mock(), self.pushed.append
    for patch in (mock.patch.object(model_info, "ui_state", state),
                  mock.patch.object(screen, "ui_state", state), mock.patch.object(screen, "BigButton", Button),
                  mock.patch.object(model_info, "active_source", lambda: self.source), mock.patch.object(screen, "active_source", lambda: self.source),
                  mock.patch.object(screen, "bundles_for_source", lambda source: [bundle("impala", "Impala")] if source == "chestnut" else [])):
      patch.start()
      self.addCleanup(patch.stop)

  def buttons(self, source="chestnut"):
    self.page._select_hardware(source)
    return self.pushed[-1]

  def test_the_default_model(self):
    self.assertEqual(screen._model_info()[0], "etcw (2026)")
    first = self.buttons()[0]
    self.assertEqual(first.text, model_info.default_model_name("chestnut").lower())
    first.click()
    self.assertNotIn(BIG, self.values)


class TestChosenModel(unittest.TestCase):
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
