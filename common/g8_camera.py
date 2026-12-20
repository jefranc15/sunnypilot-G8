"""Camera selection for the disconnected LG G8 bench."""
import os


def driver_camera_disabled_on_bench() -> bool:
  return os.path.isfile("/G8") and all(os.getenv(key) == "1" for key in (
    "G8_AGNOS", "NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "DISABLE_DRIVER",
  )) and "G8_CAMERA_TARGET_DRIVER" not in os.environ and "G8_CAMERA_TARGET_WIDE" not in os.environ


def rear_preview_enabled() -> bool:
  return (driver_camera_disabled_on_bench() and os.getenv("G8_REAR_PREVIEW") == "1" and
          "DISABLE_ROAD" not in os.environ and "DISABLE_WIDE_ROAD" not in os.environ)
