import sys
import time
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import CHESTNUT_USB_PRODUCT, USB_DEVICES_PATH, is_chestnut_usb_id

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path(chestnut: bool):
  prefix = 'big_' if chestnut else ''
  return MODELS_DIR / f'{prefix}driving_tinygrad.pkl'

def load_oob(path, chestnut=False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def parallax_selected(params=None) -> bool:
  """Parallax drives instead of the model of the model manager: it is switched on and its file is there."""
  from openpilot.common.params import Params
  from openpilot.selfdrive.modeld.parallax import download
  try:
    return (params or Params()).get_bool("ParallaxModel") and download.ready()
  except Exception:  # params library from before the setting existed
    return False

def choose_parallax(on: bool, params=None) -> None:
  """The model list: Parallax instead of the chosen Chestnut model, or that model again. Takes effect with the next start of the car"""
  from openpilot.common.params import Params
  (params or Params()).put_bool("ParallaxModel", on)

def chestnut_compiled() -> bool:
  return parallax_selected()
