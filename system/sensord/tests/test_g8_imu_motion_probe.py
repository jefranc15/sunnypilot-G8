import unittest
from openpilot.scripts.g8_imu_motion_probe import analyze, gravity_check, orientation_precheck, to_device


class TestG8MotionProbe(unittest.TestCase):
  def setUp(self):
    self.baseline = [(i * 10_000_000, .001, -.002, .003) for i in range(200)]

  def motion(self, axis, speed):
    rows = []
    for i in range(500):
      v = [.001, -.002, .003]
      v[axis] += speed if 50 <= i < 150 else 0
      rows.append((i * 10_000_000, *v))
    return rows

  def test_positive_motion_on_each_axis(self):
    for axis in range(3):
      self.assertEqual(analyze(self.baseline, self.motion(axis, 0.8), axis)['status'], 'consistent')

  def test_wrong_axis(self):
    self.assertEqual(analyze(self.baseline, self.motion(1, 0.8), 2)['status'], 'repeat_or_review')

  def test_wrong_direction(self):
    self.assertEqual(analyze(self.baseline, self.motion(2, -0.8), 2)['status'], 'repeat_or_review')

  def test_still_or_insufficient(self):
    self.assertEqual(analyze(self.baseline, self.motion(2, 0), 2)['status'], 'repeat_or_review')
    self.assertEqual(analyze([], [], 0)['status'], 'insufficient_samples')

  def test_transform(self):
    self.assertEqual(to_device([-1, 0, 0]), [0, 0, 1])


  def test_gravity_cross_check(self):
    gravity = [(i*10_000_000, 0, 0, -9.81) for i in range(200)]
    correct = analyze(self.baseline, self.motion(2, .8), 2)
    self.assertEqual(gravity_check(gravity, gravity, gravity, correct)['status'], 'consistent_vertical_rotation')
    wrong = analyze(self.baseline, self.motion(1, .8), 2)
    self.assertEqual(gravity_check(gravity, gravity, gravity, wrong)['status'], 'stable_gravity_gyro_axis_disagrees')
    moved = [(i*10_000_000, -9.81, 0, 0) for i in range(200)]
    self.assertEqual(gravity_check(gravity, moved, moved, correct)['status'], 'gravity_changed_motion_not_pure_yaw')
    nonupright = [(i*10_000_000, 0, -9.81, 0) for i in range(200)]
    self.assertEqual(gravity_check(nonupright, nonupright, nonupright, wrong)['status'], 'vertical_rotation_but_device_not_upright')


  def test_orientation_precheck(self):
    upright = [(i*10_000_000, -.31, -.20, -9.80) for i in range(100)]
    side = [(i*10_000_000, -1.90, -9.54, .34) for i in range(100)]
    self.assertEqual(orientation_precheck(upright)['status'], 'upright')
    self.assertEqual(orientation_precheck(side)['status'], 'not_in_expected_device_frame')
    self.assertEqual(orientation_precheck([])['status'], 'insufficient_samples')


if __name__ == '__main__':
  unittest.main()
