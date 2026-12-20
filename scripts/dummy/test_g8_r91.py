import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from common import g8_camera as camera
from scripts.dummy.g8_camera_timing import analyze


class TestR91(unittest.TestCase):
  def test_preview(self):
    with tempfile.TemporaryDirectory() as directory, patch.dict(camera.os.environ, {"NOBOARD": "1", "G8_DUMMY_ALLOW_ONROAD": "1"}), \
         patch.object(camera, "BORDER_REQUEST", Path(directory) / "preview"), \
         patch.object(camera.time, "monotonic", return_value=100), patch.object(camera, "rear_preview_enabled") as bench:
      bench.return_value = True
      self.assertFalse(camera.green_preview_active())
      for start, expected in (("bad", False), ("101", False), ("100", True), ("90.01", True), ("90", False)):
        camera.BORDER_REQUEST.write_text(start)
        self.assertEqual(camera.green_preview_active(), expected)
      camera.BORDER_REQUEST.write_text("100")
      bench.return_value = False
      self.assertFalse(camera.green_preview_active())

  def test_fixed_offset_and_missing_frames(self):
    road = {i: i * 50000000 for i in (1, 2, 4)}
    wide = {i: t + 18000000 for i, t in road.items()}
    rp, wp, skew, nearest = analyze(road, wide, [(1, 1), (2, 2), (3, 3), (4, 4)])
    self.assertAlmostEqual(rp, 50)
    self.assertAlmostEqual(wp, 50)
    np.testing.assert_equal(skew, [18, 18, 18])
    np.testing.assert_equal(nearest, skew)

  def test_drift_and_pair_switch(self):
    road = {i: i * 50000000 for i in range(1, 5)}
    wide = {i: t + 26000000 - 400000*i for i, t in road.items()}
    rp, wp, skew, nearest = analyze(road, wide, [(2, 1), (3, 3), (4, 3)])
    self.assertAlmostEqual(wp - rp, -0.4)
    np.testing.assert_allclose(skew, [-24.4, 24.8, -25.2])
    np.testing.assert_allclose(nearest, [24.4, 24.8, 24.4])

  def test_no_match(self):
    with self.assertRaises(ValueError):
      analyze({1: 1, 2: 2}, {1: 1, 2: 2}, [(1, 3)])
