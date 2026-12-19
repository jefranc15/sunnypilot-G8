import math
import unittest
from openpilot.scripts.g8_imu_motion_probe import analyze, gravity_check, orientation_precheck, tilt_endpoint_check, to_device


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

  def tilt_capture(self, axis, radians=.8, endpoint=None, wobble=False):
    # Independently construct stationary endpoint using the analytic single-axis rotation.
    # Optional closed pitch/roll excursion makes the path noisy without changing net attitude.
    bias = [.001, -.002, .003]
    def rows(start, count, accel):
      return {'accelerometer': [(i*10_000_000, *accel) for i in range(start, start+count)],
              'gyroscope': [(i*10_000_000, *bias) for i in range(start, start+count)]}
    g = [0., 0., -9.81]
    before = rows(0, 200, g)
    motion = rows(200, 600, g)
    angle = radians if endpoint is None else endpoint
    last = [0., -9.81*math.sin(angle), -9.81*math.cos(angle)] if axis == 0 else [9.81*math.sin(angle), 0., -9.81*math.cos(angle)]
    end = rows(800, 200, last)
    for i in range(600):
      v = list(bias)
      if 300 <= i < 400:
        v[axis] += radians
      if wobble:
        other = 1-axis
        if 50 <= i < 150:
          v[other] += .5
        elif 150 <= i < 250:
          v[other] -= .5
      motion['gyroscope'][i] = ((i+200)*10_000_000, *v)
    return before, motion, end

  def test_tilt_endpoints_roll_and_pitch(self):
    for axis in (0, 1):
      before, motion, end = self.tilt_capture(axis)
      check = tilt_endpoint_check(before, motion, end, axis)
      self.assertEqual(check['status'], 'consistent_tilt_endpoint')
      self.assertAlmostEqual(check['gravity_projected_tilt_deg'], math.degrees(.8), places=1)
      self.assertLess(check['gyro_gravity_endpoint_error_deg'], .1)

  def test_tilt_endpoint_with_closed_cross_axis_wobble(self):
    before, motion, end = self.tilt_capture(0, wobble=True)
    path = analyze(before['gyroscope'], motion['gyroscope'], 0)
    self.assertEqual(path['status'], 'repeat_or_review')
    self.assertEqual(tilt_endpoint_check(before, motion, end, 0)['status'], 'consistent_tilt_endpoint')

  def test_tilt_endpoint_disagreement(self):
    before, motion, end = self.tilt_capture(0, endpoint=.45)
    self.assertEqual(tilt_endpoint_check(before, motion, end, 0)['status'], 'gyro_gravity_endpoint_disagree')

  def test_tilt_endpoint_wrong_sign(self):
    before, motion, end = self.tilt_capture(0, radians=-.8)
    self.assertEqual(tilt_endpoint_check(before, motion, end, 0)['status'], 'unexpected_tilt_direction_or_magnitude')

  def test_tilt_endpoint_moving_after(self):
    before, motion, end = self.tilt_capture(0)
    end['gyroscope'] = [(t, x+.2, y, z) for t,x,y,z in end['gyroscope']]
    self.assertEqual(tilt_endpoint_check(before, motion, end, 0)['status'], 'unstable_stationary_endpoints')

  def test_tilt_endpoint_gap(self):
    before, motion, end = self.tilt_capture(0)
    del motion['gyroscope'][100:120]
    self.assertEqual(tilt_endpoint_check(before, motion, end, 0)['status'], 'incomplete_gyro_integration')


if __name__ == '__main__':
  unittest.main()
