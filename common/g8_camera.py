"""Camera selection for the disconnected LG G8 bench."""
import os
import time
from pathlib import Path

import numpy as np


G8_SIZE = (2016, 1136)
G8_WIDE_FOCAL = 960.4002617

# Fixed G8 checkerboard rotation in device axes, applied after main calibration.
G8_WIDE_FROM_MAIN_DEVICE = np.array([
  [0.9998241445177859, -0.010879363566647414, -0.015274799103824777],
  [0.010868295912057591, 0.9999406123647772, -0.0008073955179051096],
  [0.015282675919008872, 0.0006412424963193366, 0.9998830074687816],
], dtype=np.float64)


def wide_from_calib(device_from_calib):
  return G8_WIDE_FROM_MAIN_DEVICE @ device_from_calib


def driver_camera_disabled_on_bench() -> bool:
  return os.path.isfile("/G8") and all(os.getenv(key) == "1" for key in (
    "G8_AGNOS", "NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "DISABLE_DRIVER",
  )) and "G8_CAMERA_TARGET_DRIVER" not in os.environ and "G8_CAMERA_TARGET_WIDE" not in os.environ


def rear_preview_enabled() -> bool:
  return (driver_camera_disabled_on_bench() and os.getenv("G8_REAR_PREVIEW") == "1" and
          "DISABLE_ROAD" not in os.environ and "DISABLE_WIDE_ROAD" not in os.environ)


BORDER_REQUEST = Path("/run/g8-dummy-onroad/green-preview")
PREVIEW_SECONDS = 10


def green_preview_active() -> bool:
  """Read only from the disconnected preview UI. Never change engagement."""
  if not rear_preview_enabled():
    return False
  try:
    with BORDER_REQUEST.open() as handle:
      start = float(handle.read(64))
    return 0 <= time.monotonic() - start < PREVIEW_SECONDS
  except (OSError, ValueError):
    return False
