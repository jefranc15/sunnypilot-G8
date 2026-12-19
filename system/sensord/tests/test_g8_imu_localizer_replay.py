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


if __name__ == '__main__':
  unittest.main()
