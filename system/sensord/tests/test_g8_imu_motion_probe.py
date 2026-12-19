import unittest
from openpilot.scripts.g8_imu_motion_probe import analyze, to_device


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


if __name__ == '__main__':
  unittest.main()
