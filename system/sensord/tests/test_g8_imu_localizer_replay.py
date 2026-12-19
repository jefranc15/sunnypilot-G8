import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from openpilot.scripts import g8_imu_localizer_replay as replay


class Event:
  def __init__(self, name, time, msg):
    self.name = name
    self.logMonoTime = int(time * 1e9)
    self.valid = True
    setattr(self, name, msg)

  def which(self):
    return self.name

  def as_builder(self):
    return copy.deepcopy(self)

  def as_reader(self):
    return self


def sensor(name, time, vector):
  field = replay.SENSOR_FIELDS[name]
  return Event(name, time, SimpleNamespace(timestamp=int(time*1e9), source='android',
                                           which=lambda: field, **{field: SimpleNamespace(v=vector)}))


class FakeEstimator:
  calls = []
  def __init__(self, debug):
    self.kf = SimpleNamespace(x=np.zeros(18), P=np.eye(18))
    self.device_from_calib = np.eye(3)
  def handle_log(self, t, which, msg):
    if which in replay.SENSOR_FIELDS:
      self.calls.append((t, which, list(getattr(msg, replay.SENSOR_FIELDS[which]).v), msg.timestamp, msg.source))
    return SimpleNamespace(name='SUCCESS')


class TestG8Replay(unittest.TestCase):
  def test_transform_is_involution(self):
    self.assertEqual(replay.transform(replay.transform([1, 2, 3])), [1, 2, 3])

  def test_gravity_orientation(self):
    self.assertEqual(replay.stationary_gravity([[9.81, 0, 0]])['angle_from_negative_z_deg'], 90)
    self.assertEqual(replay.stationary_gravity([[0, 0, -9.81]])['angle_from_negative_z_deg'], 0)

  def test_nonfinite_summary(self):
    self.assertIsNone(replay.finite_summary([float('nan')]))
    self.assertEqual(replay.finite_summary([10, 12, float('inf')])['samples'], 2)

  def test_readonly_ab_loop_both_input_frames(self):
    for frame, original_accel in [('legacy-device', [0, 0, -9.81]), ('ssc', [9.81, 0, 0])]:
      with self.subTest(frame=frame), tempfile.TemporaryDirectory() as td:
        f = Path(td)/'00000077--abc--5'/'rlog.zst'
        f.parent.mkdir()
        f.write_bytes(b'untouched')
        accel = sensor('accelerometer', 25.1, original_accel)
        gyro = sensor('gyroscope', 25.2, [1., 2., 3.])
        events = [
          Event('carParams', 1., SimpleNamespace(steerRatio=17.)),
          Event('carState', 25., SimpleNamespace(vEgo=0.)),
          accel, gyro,
          Event('cameraOdometry', 25.3, SimpleNamespace(rot=[0., 0., 0.])),
          Event('liveParameters', 25.4, SimpleNamespace(steerRatio=28.))]
        module = ModuleType('openpilot.selfdrive.locationd.locationd')
        module.LocationEstimator = FakeEstimator
        module.States = SimpleNamespace(NED_ORIENTATION=slice(0,3), ANGULAR_VELOCITY=slice(6,9),
                                        GYRO_BIAS=slice(9,12), ACCELERATION=slice(12,15))
        FakeEstimator.calls = []
        stdout = io.StringIO()
        with patch.object(replay, 'read_segment', return_value=events), \
             patch.dict(sys.modules, {'openpilot.selfdrive.locationd.locationd': module}), \
             patch.object(sys, 'argv', ['replay', '--published-frame', frame, str(f)]), \
             contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(io.StringIO()):
          replay.main()
        result = json.loads(stdout.getvalue())
        self.assertEqual(result['status'], 'replay_finished_not_safety_validation')
        self.assertEqual(result['logged_carParams_steerRatio']['last'], 17.)
        self.assertEqual(result['logged_liveParameters_steerRatio']['last'], 28.)
        self.assertEqual(result['modes']['legacy']['stationary_gravity']['angle_from_negative_z_deg'], 90.)
        self.assertEqual(result['modes']['corrected']['stationary_gravity']['angle_from_negative_z_deg'], 0.)
        self.assertEqual(FakeEstimator.calls[0][2], [0, 0, -9.81])
        self.assertEqual(FakeEstimator.calls[1][2], [9.81, 0, 0])
        self.assertEqual(FakeEstimator.calls[0][3:], FakeEstimator.calls[1][3:])
        self.assertEqual(accel.accelerometer.acceleration.v, original_accel)
        self.assertEqual(gyro.gyroscope.gyroUncalibrated.v, [1., 2., 3.])
        self.assertEqual(f.read_bytes(), b'untouched')


class FakeLearner:
  def __init__(self, cp, sr, stiffness, offset):
    self.reset()
    self.sr = sr
    self.active = True
    self.calls = []

  def reset(self, *a):
    pass

  def handle_log(self, t, which, msg):
    self.calls.append((t, which, msg))
    if which == 'livePose':
      self.sr += msg.angularVelocityDevice.z

  def get_msg(self, valid):
    return SimpleNamespace(liveParameters=SimpleNamespace(
      steerRatio=self.sr, steerRatioStd=.5, stiffnessFactor=1.,
      angleOffsetAverageDeg=0., roll=0., steerRatioValid=True, valid=True))


def make_pose(t, yaw=0., valid=True):
  return SimpleNamespace(timestamp=int(t*1e9), posenetOK=True, sensorsOK=True, inputsOK=True,
                         angularVelocityDevice=SimpleNamespace(z=yaw, valid=valid),
                         orientationNED=SimpleNamespace(valid=valid), velocityDevice=SimpleNamespace(valid=valid),
                         accelerationDevice=SimpleNamespace(valid=valid))


class FakePoseEstimator:
  def __init__(self, t, yaw):
    self.kf = SimpleNamespace(x=np.zeros(18), P=np.eye(18), t=t)
    self.yaw = yaw

  def get_msg(self, **kwargs):
    return Event('livePose', self.kf.t, make_pose(self.kf.t, self.yaw))


class TestLearnerComparison(unittest.TestCase):
  def make_comparison(self):
    c = replay.LearnerComparison()
    module = ModuleType('openpilot.selfdrive.locationd.paramsd')
    module.VehicleParamsLearner = FakeLearner
    cp = SimpleNamespace(carFingerprint='vehicle', steerRatio=17., mass=1500.,
                         rotationalInertia=2500., centerToFront=1.2, wheelbase=2.5,
                         tireStiffnessFront=80000., tireStiffnessRear=80000.)
    with patch.dict(sys.modules, {'openpilot.selfdrive.locationd.paramsd': module}):
      c.receive_carparams(cp)
      c.receive_carparams(cp)
      with self.assertRaises(ValueError):
        c.receive_carparams(SimpleNamespace(**(vars(cp) | {'steerRatio': 18.})))
    return c

  def test_three_arms_equal_seed_and_common_timing(self):
    c = self.make_comparison()
    c.observe_input(24.8, 'liveCalibration', SimpleNamespace())
    c.observe_input(24.9, 'carState', SimpleNamespace())
    c.observe_input(24.95, 'carState', SimpleNamespace())
    estimators = {'legacy': FakePoseEstimator(25., 1.),
                  'corrected': FakePoseEstimator(25.01, .1)}
    recorded = make_pose(25., .5, valid=False)
    recorded.posenetOK = False
    c.on_pose(25.05, recorded, estimators, True)
    r = c.report()
    self.assertEqual(r['initial_steer_ratio'], 17.)
    self.assertEqual(r['counts']['compared_pose_frames'], 1)
    self.assertEqual(r['modes']['logged_pose']['steer_ratio']['last'], 17.5)
    self.assertEqual(r['modes']['legacy']['steer_ratio']['last'], 18.)
    self.assertEqual(r['modes']['corrected']['steer_ratio']['last'], 17.1)
    for learner in c.learners.values():
      self.assertEqual([call[:2] for call in learner.calls], [(24.8, 'liveCalibration'), (24.95, 'carState'), (25.05, 'livePose')])
      pose = learner.calls[-1][2]
      self.assertEqual(pose.timestamp, recorded.timestamp)
      self.assertFalse(pose.angularVelocityDevice.valid)
      self.assertFalse(pose.posenetOK)

  def test_stale_or_misaligned_pose_skips_all_arms(self):
    c = self.make_comparison()
    c.observe_input(24.8, 'liveCalibration', SimpleNamespace())
    c.observe_input(24.9, 'carState', SimpleNamespace())
    estimators = {'legacy': FakePoseEstimator(25., 1.),
                  'corrected': FakePoseEstimator(25.3, .1)}
    c.on_pose(25.05, make_pose(25.), estimators, True)
    self.assertEqual(c.counts['localizer_timestamp_mismatch_skipped_all_arms'], 1)
    c.on_pose(26., make_pose(26.), estimators, True)
    self.assertEqual(c.counts['stale_inputs_skipped_all_arms'], 1)
    self.assertTrue(all(not l.calls for l in c.learners.values()))


if __name__ == '__main__':
  unittest.main()
