import os
import unittest
from unittest.mock import patch

import numpy as np

from common.g8_camera import G8_SIZE, G8_WIDE_FOCAL, driver_camera_disabled, driver_camera_disabled_on_bench, rear_preview_enabled, wide_from_calib


class TestG8RearPreview(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.dict(os.environ, dict.fromkeys(
      ("G8_AGNOS", "NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "DISABLE_DRIVER", "G8_REAR_PREVIEW", "G8_WIDE_SYNC"), "1"), clear=True))
    os.environ["FINGERPRINT"] = "HONDA_E"
    self.marker = self.enterContext(patch("os.path.isfile", return_value=True))

  def test_wide_geometry(self):
    self.assertEqual(G8_SIZE, (2016, 1136))
    self.assertAlmostEqual(G8_WIDE_FOCAL, 960.4002617)
    r = wide_from_calib(np.eye(3))
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-10)
    self.assertAlmostEqual(np.linalg.det(r), 1.)
    np.testing.assert_allclose(r[:, 0], [0.99982414, 0.01086830, 0.01528268], atol=1e-8)
    turn = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    np.testing.assert_allclose(wide_from_calib(turn), r @ turn)

  def test_disconnected(self):
    self.assertTrue(driver_camera_disabled())
    self.assertTrue(driver_camera_disabled_on_bench())
    self.assertTrue(rear_preview_enabled())
    self.marker.return_value = False
    self.assertFalse(driver_camera_disabled())
    self.assertFalse(rear_preview_enabled())

  def test_live_configuration_does_not_require_dummy(self):
    with patch.dict(os.environ, {"NOBOARD": "0", "G8_DUMMY_ALLOW_ONROAD": "0"}):
      self.assertTrue(driver_camera_disabled())
      self.assertFalse(driver_camera_disabled_on_bench())
      self.assertTrue(rear_preview_enabled())

  def test_monitoring_exception_requires_all_dummy_flags(self):
    for key in ("NOBOARD", "G8_DUMMY_ALLOW_ONROAD", "FINGERPRINT"):
      with self.subTest(key=key), patch.dict(os.environ):
        del os.environ[key]
        self.assertFalse(driver_camera_disabled_on_bench())
        self.assertTrue(rear_preview_enabled())
    with patch.dict(os.environ, {"FINGERPRINT": "TOYOTA_YARIS_CROSS_HEV"}):
      self.assertFalse(driver_camera_disabled_on_bench())

  def test_driver_required_when_live_layout_disabled(self):
    for key in ("G8_AGNOS", "DISABLE_DRIVER"):
      with self.subTest(key=key), patch.dict(os.environ, {key: "0"}):
        self.assertFalse(driver_camera_disabled())
        self.assertFalse(rear_preview_enabled())

  def test_explicit_targets(self):
    for key in ("G8_CAMERA_TARGET_DRIVER", "G8_CAMERA_TARGET_WIDE"):
      with self.subTest(key=key), patch.dict(os.environ, {key: "1"}):
        self.assertFalse(driver_camera_disabled())
        self.assertFalse(rear_preview_enabled())

  def test_no_preview(self):
    for opts in ({"G8_REAR_PREVIEW": "0"}, {"DISABLE_ROAD": "1"}, {"DISABLE_WIDE_ROAD": "1"}):
      with self.subTest(opts=opts), patch.dict(os.environ, opts):
        self.assertFalse(rear_preview_enabled())


if __name__ == "__main__":
  unittest.main()
