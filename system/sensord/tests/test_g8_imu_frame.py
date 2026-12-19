import unittest
from openpilot.system.sensord.g8_imu_frame import ssc_to_sensor_event, sensor_event_to_device
from openpilot.scripts.g8_imu_frame_probe import summarize


class TestG8ImuFrame(unittest.TestCase):
  def test_ssc_publisher_preserves_axes(self):
    self.assertEqual(ssc_to_sensor_event([1.0, -2.0, 3.0]), [1.0, -2.0, 3.0])

  def test_device_frame_axis_basis(self):
    for raw, expected in (
      ([1, 0, 0], [0, 0, -1]),
      ([0, 1, 0], [0, -1, 0]),
      ([0, 0, 1], [-1, 0, 0]),
    ):
      self.assertEqual(sensor_event_to_device(ssc_to_sensor_event(raw)), expected)

  def test_previous_double_transform_cancels(self):
    raw = [1, -2, 3]
    self.assertEqual(sensor_event_to_device(sensor_event_to_device(raw)), raw)
    self.assertNotEqual(sensor_event_to_device(ssc_to_sensor_event(raw)), raw)

  def test_synthetic_stationary_specific_force(self):
    # Assumed mount, synthetic upward specific force along raw portrait +X.
    self.assertEqual(sensor_event_to_device(ssc_to_sensor_event([9.81, 0, 0])), [0, 0, -9.81])

  def test_synthetic_yaw(self):
    # Positive device yaw (down axis) projects onto raw -X.
    self.assertEqual(sensor_event_to_device(ssc_to_sensor_event([-0.2, 0, 0])), [0, 0, 0.2])

  def test_no_scale_change(self):
    raw = [0.25, -2.0, 9.76]
    device = sensor_event_to_device(ssc_to_sensor_event(raw))
    self.assertAlmostEqual(sum(v * v for v in raw), sum(v * v for v in device))


  def test_probe_legacy_sample(self):
    out = summarize([[0.0, 0.0, -9.81]] * 10, 'legacy-device')
    self.assertEqual(out['localizer_input_median_xyz'], [9.81, 0.0, 0.0])
    self.assertEqual(out['expected_device_median_xyz'], [0.0, 0.0, -9.81])

  def test_probe_candidate_sample(self):
    out = summarize([[9.81, 0.0, 0.0]] * 10, 'ssc')
    self.assertEqual(out['localizer_input_median_xyz'], [0.0, 0.0, -9.81])
    self.assertEqual(out['expected_device_median_xyz'], [0.0, 0.0, -9.81])
    self.assertIsNone(summarize([], 'ssc'))


if __name__ == '__main__':
  unittest.main()
