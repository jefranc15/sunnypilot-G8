import os
import unittest
from unittest.mock import patch

from common.g8_camera import driver_camera_disabled_on_bench, rear_preview_enabled


class TestG8RearPreview(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.dict(os.environ, dict.fromkeys(
      ("G8_AGNOS", "NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "DISABLE_DRIVER", "G8_REAR_PREVIEW"), "1"), clear=True))
    self.marker = self.enterContext(patch("os.path.isfile", return_value=True))

  def test_disconnected(self):
    self.assertTrue(driver_camera_disabled_on_bench())
    self.assertTrue(rear_preview_enabled())
    self.marker.return_value = False
    self.assertFalse(driver_camera_disabled_on_bench())
    self.assertFalse(rear_preview_enabled())

  def test_driver_required_by_default(self):
    for key in ("G8_AGNOS", "NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "DISABLE_DRIVER"):
      with self.subTest(key=key), patch.dict(os.environ, {key: "0"}):
        self.assertFalse(driver_camera_disabled_on_bench())
        self.assertFalse(rear_preview_enabled())

  def test_explicit_targets(self):
    for key in ("G8_CAMERA_TARGET_DRIVER", "G8_CAMERA_TARGET_WIDE"):
      with self.subTest(key=key), patch.dict(os.environ, {key: "1"}):
        self.assertFalse(driver_camera_disabled_on_bench())
        self.assertFalse(rear_preview_enabled())

  def test_no_preview(self):
    for opts in ({"G8_REAR_PREVIEW": "0"}, {"DISABLE_ROAD": "1"}, {"DISABLE_WIDE_ROAD": "1"}):
      with self.subTest(opts=opts), patch.dict(os.environ, opts):
        self.assertFalse(rear_preview_enabled())


if __name__ == "__main__":
  unittest.main()
