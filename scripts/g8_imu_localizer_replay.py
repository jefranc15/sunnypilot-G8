#!/usr/bin/env python3
"""Offline A/B replay of the Python location estimator on local G8 rlogs.

No manager, messaging publisher, driving process, Params modifications or log
rewrites. This is direct handler replay, not a full process replay or native LLK
test. Input-frame provenance must be confirmed by the operator.
"""
import argparse
import bz2
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import statistics
import sys

SENSOR_FIELDS = {'accelerometer': 'acceleration', 'gyroscope': 'gyroUncalibrated'}
INPUTS = set(SENSOR_FIELDS) | {'cameraOdometry', 'liveCalibration', 'carState'}
READ_TYPES = INPUTS | {'liveParameters', 'carParams', 'livePose'}
WARMUP_S = 20.0


def transform(v):
  """Legacy publisher's transform is its own inverse."""
  return [-v[2], -v[1], -v[0]]


def values_ok(v):
  return len(v) == 3 and all(math.isfinite(x) for x in v)


def read_segment(path):
  # Only local, explicitly supplied files, no LogReader URL/source fallback.
  from cereal import log
  if path.suffix == '.zst':
    import zstandard
    with path.open('rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as reader:
      data = reader.read()
  elif path.suffix == '.bz2':
    with bz2.open(path, 'rb') as f:
      data = f.read()
  else:
    data = path.read_bytes()
  return sorted((e for e in log.Event.read_multiple_bytes(data) if e.which() in READ_TYPES),
                key=lambda e: e.logMonoTime)


def finite_summary(values):
  clean = [float(x) for x in values if math.isfinite(x)]
  if not clean:
    return None
  ordered = sorted(clean)
  return {'samples': len(clean), 'first': round(clean[0], 5), 'last': round(clean[-1], 5),
          'min': round(ordered[0], 5), 'median': round(statistics.median(ordered), 5),
          'p95': round(ordered[int(.95*(len(ordered)-1))], 5), 'max': round(ordered[-1], 5)}


def vector_median(rows):
  return [round(statistics.median(v[i] for v in rows), 5) for i in range(3)] if rows else None


def stationary_gravity(rows):
  v = vector_median(rows)
  if v is None:
    return None
  mag = math.sqrt(sum(x*x for x in v))
  tilt = math.degrees(math.acos(max(-1., min(1., -v[2]/mag)))) if mag else None
  return {'samples': len(rows), 'median_device_xyz_m_s2': v,
          'median_vector_norm_m_s2': round(mag, 5),
          'angle_from_negative_z_deg': round(tilt, 3) if tilt is not None else None}


def segment_order(path):
  route, index = path.parent.name.rsplit('--', 1)
  return route, int(index)


class LearnerComparison:
  """Approximate paramsd's livePose-poll batching without running its daemon.

  Both generated pose streams keep recorded validity flags/timestamps. The
  logged-pose arm helps reveal discrepancies caused by fresh localization
  initialization or simplified replay scheduling. Nothing is published.
  """
  def __init__(self):
    self.learners = {}
    self.cp_signature = None
    self.latest = {}
    self.pending = {}
    self.counts = Counter()
    self.series = defaultdict(lambda: defaultdict(list))
    self.seed = None

  def receive_carparams(self, cp):
    from openpilot.selfdrive.locationd.paramsd import VehicleParamsLearner

    fields = ('steerRatio', 'mass', 'rotationalInertia', 'centerToFront',
              'wheelbase', 'tireStiffnessFront', 'tireStiffnessRear')
    signature = (str(cp.carFingerprint), *(float(getattr(cp, k)) for k in fields))
    if self.cp_signature is not None:
      if signature != self.cp_signature:
        raise ValueError('CarParams changed during learner replay; refusing mixed vehicle parameters')
      return
    if any(not math.isfinite(v) or v <= 0 for v in signature[1:]) or cp.wheelbase <= cp.centerToFront:
      raise ValueError('Recorded CarParams lack valid vehicle model constants')
    self.cp_signature = signature
    self.seed = float(cp.steerRatio)

    class TrackingLearner(VehicleParamsLearner):
      def __init__(self, *args):
        self.replay_resets = 0
        super().__init__(*args)
        self.replay_resets = 0

      def reset(self, *args, **kw):
        self.replay_resets += 1
        return super().reset(*args, **kw)

    self.learners = {mode: TrackingLearner(cp, self.seed, 1.0, 0.0)
                     for mode in ('logged_pose', 'legacy', 'corrected')}

  def observe_input(self, t, which, msg):
    self.latest[which] = (t, msg)
    self.pending[which] = (t, msg)

  def on_pose(self, t, recorded, estimators, warmed_up):
    if not self.learners or any(k not in self.latest for k in ('carState', 'liveCalibration')):
      self.counts['missing_cp_or_inputs'] += 1
      return
    if not warmed_up:
      self.counts['warmup_frames_skipped'] += 1
      return
    if any(not 0 <= t-self.latest[k][0] <= limit for k, limit in (('carState', .5), ('liveCalibration', 1.0))):
      self.counts['stale_inputs_skipped_all_arms'] += 1
      return
    pose_t = recorded.timestamp * 1e-9
    if not 0 < pose_t or abs(t-pose_t) > .5:
      self.counts['bad_recorded_pose_timestamp'] += 1
      return
    import numpy as np
    generated = {}
    for mode, estimator in estimators.items():
      kf = estimator.kf
      if not np.isfinite(kf.x).all() or not np.isfinite(kf.P).all() or not math.isfinite(kf.t):
        self.counts['nonfinite_localizer_state_skipped_all_arms'] += 1
        return
      if abs(kf.t-pose_t) > .15:
        self.counts['localizer_timestamp_mismatch_skipped_all_arms'] += 1
        return
      event = estimator.get_msg(sensors_valid=bool(recorded.sensorsOK),
                                inputs_valid=bool(recorded.inputsOK),
                                filter_valid=bool(recorded.angularVelocityDevice.valid))
      pose = event.livePose
      # Keep transport and measurement validity and time common to all arms.
      # Only pose values/covariances are replaced by replayed estimates.
      pose.timestamp = recorded.timestamp
      pose.posenetOK = recorded.posenetOK
      for field in ('orientationNED', 'velocityDevice', 'angularVelocityDevice', 'accelerationDevice'):
        getattr(pose, field).valid = getattr(recorded, field).valid
      generated[mode] = event

    # Approximate the real paramsd poll: use latest updated car/calibration
    # message in each batch, sorted by recorded event publication time.
    for mode, learner in self.learners.items():
      pose = recorded if mode == 'logged_pose' else generated[mode].as_reader().livePose
      batch = [(time, kind, msg) for kind, (time, msg) in self.pending.items()]
      batch.append((t, 'livePose', pose))
      for time, kind, msg in sorted(batch, key=lambda x: x[0]):
        learner.handle_log(time, kind, msg)
      # get_msg builds a Cap'n Proto event in memory and does not publish it.
      result = learner.get_msg(valid=True).liveParameters
      m = self.series[mode]
      for field in ('steerRatio', 'steerRatioStd', 'stiffnessFactor', 'angleOffsetAverageDeg'):
        m[field].append(float(getattr(result, field)))
      m['road_roll_deg'].append(math.degrees(float(result.roll)))
      m['active'].append(bool(learner.active))
      m['steerRatioValid'].append(bool(result.steerRatioValid))
      m['learner_internal_valid'].append(bool(result.valid))
    self.pending.clear()
    self.counts['compared_pose_frames'] += 1

  def report(self):
    return {
      'scope': 'actual VehicleParamsLearner, in-memory only, fresh equal CP ratio seeds, stiffness 1, offset 0; logged pose validity/timing common across arms; approximated livePose-poll batching',
      'status': 'comparison_finished_not_safety_validation' if self.counts['compared_pose_frames'] else 'insufficient_comparison_data',
      'initial_steer_ratio': self.seed,
      'counts': dict(self.counts),
      'modes': {mode: {
        'filter_reset_calls': learner.replay_resets,
        'steer_ratio': finite_summary(self.series[mode]['steerRatio']),
        'steer_ratio_std': finite_summary(self.series[mode]['steerRatioStd']),
        'stiffness_factor': finite_summary(self.series[mode]['stiffnessFactor']),
        'angle_offset_average_deg': finite_summary(self.series[mode]['angleOffsetAverageDeg']),
        'road_roll_deg': finite_summary(self.series[mode]['road_roll_deg']),
        'active_frames': sum(self.series[mode]['active']),
        'steer_ratio_valid_frames': sum(self.series[mode]['steerRatioValid']),
        'learner_internal_valid_frames': sum(self.series[mode]['learner_internal_valid']),
      } for mode, learner in self.learners.items()},
      'limitations': [
        'Not the paramsd daemon: no IPC, full all_checks gating, historical cached learner state, or controls.',
        'Learner starts after 20 seconds of localization warmup, with the recorded CarParams steerRatio.',
        'Generated livePose values/covariances come from fresh localization filters; pose timestamps and validity flags come from the logged livePose.',
        'Only latest updated carState and liveCalibration per valid pose are fed, approximating the SubMaster poll.',
        'Logged-pose arm is a control using original recorded localization, not a reproduction of historical persisted learner state.',
        'A better learned steer ratio does not by itself establish a safe drive configuration.',
      ],
    }



def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--published-frame', required=True, choices=('legacy-device', 'ssc'))
  parser.add_argument('--learner-replay', action='store_true', help='also compare actual learner on logged and reconstructed poses')
  parser.add_argument('paths', type=Path, nargs='+')
  args = parser.parse_args()
  paths = sorted({p.resolve(strict=True) for p in args.paths}, key=segment_order)
  keys = [segment_order(p) for p in paths]
  if any(not p.is_file() or p.name not in ('rlog', 'rlog.zst', 'rlog.bz2') for p in paths):
    parser.error('Supply full local rlog files only.')
  if len({key[0] for key in keys}) != 1 or any(b[1] != a[1]+1 for a,b in zip(keys, keys[1:])):
    parser.error('Supply consecutive segments of one route; gaps are not silently replayed.')

  import numpy as np
  from openpilot.selfdrive.locationd.locationd import LocationEstimator, States

  class TrackingEstimator(LocationEstimator):
    def __init__(self):
      super().__init__(debug=False)
      self.resets = 0

    def reset(self, *a, **kw):
      self.resets += 1
      return super().reset(*a, **kw)

  estimators = {'legacy': TrackingEstimator(), 'corrected': TrackingEstimator()}
  comparison = LearnerComparison() if args.learner_replay else None
  counts = {mode: defaultdict(Counter) for mode in estimators}
  stationary = defaultdict(list)
  metrics = {mode: defaultdict(list) for mode in estimators}
  sources = defaultdict(Counter)
  quantities = Counter()
  logged_sr, logged_cp_sr, logged_yaw = [], [], []
  first_t = last_t = None
  speed, speed_time = None, None
  for path in paths:
    print(f'Reading {path.parent.name}/{path.name}', file=sys.stderr, flush=True)
    events = read_segment(path)
    for event in events:
      if not event.valid:
        quantities['invalid_log_events_skipped'] += 1
        continue
      t = event.logMonoTime * 1e-9
      if first_t is None:
        first_t = t
      if last_t is not None and t < last_t:
        # Explicitly flag segment boundary overlap instead of reordering or
        # feeding a backward clock to either estimator.
        quantities['out_of_order_events_skipped'] += 1
        continue
      last_t = t
      which = event.which()
      msg = getattr(event, which)
      quantities[which] += 1
      if which == 'liveParameters':
        logged_sr.append(float(msg.steerRatio))
        continue
      if which == 'carParams':
        logged_cp_sr.append(float(msg.steerRatio))
        if comparison is not None:
          comparison.receive_carparams(msg)
        continue
      if which == 'livePose':
        if msg.angularVelocityDevice.valid:
          logged_yaw.append(float(msg.angularVelocityDevice.z))
        if comparison is not None:
          comparison.on_pose(t, msg, estimators, t-first_t >= WARMUP_S)
        continue
      if which == 'carState':
        speed, speed_time = abs(float(msg.vEgo)), t
      if comparison is not None and which in ('carState', 'liveCalibration'):
        comparison.observe_input(t, which, msg)
      sensor_field = SENSOR_FIELDS.get(which)
      raw = None
      if sensor_field:
        sources[which][str(msg.source)] += 1
        # This comparison is specifically for G8 Android sensor events.
        if str(msg.source) != 'android' or msg.which() != sensor_field:
          quantities['non_g8_or_wrong_sensor_union_skipped'] += 1
          continue
        raw = list(getattr(msg, sensor_field).v)
        if not values_ok(raw):
          quantities['nonfinite_or_wrong_length_sensor_skipped'] += 1
          continue
      for mode, estimator in estimators.items():
        input_msg = msg
        if raw is not None:
          # Reconstruct both published frames in RAM, leaving timestamps,
          # source, validity and the original on-disk event untouched.
          ssc = transform(raw) if args.published_frame == 'legacy-device' else raw
          published = transform(ssc) if mode == 'legacy' else ssc
          if published != raw:
            copy = event.as_builder()
            getattr(getattr(copy, which), sensor_field).v = published
            input_msg = getattr(copy.as_reader(), which)
          if (which == 'accelerometer' and speed is not None and speed < .3 and
              0 <= t-speed_time <= .5 and msg.timestamp > 0 and
              abs(t-msg.timestamp*1e-9) <= .1):
            stationary[mode].append(transform(published))
        result = estimator.handle_log(t, which, input_msg)
        counts[mode][which][result.name] += 1
        if which != 'cameraOdometry' or result.name != 'SUCCESS' or t-first_t < WARMUP_S:
          continue
        x = np.asarray(estimator.kf.x, dtype=float)
        P = np.asarray(estimator.kf.P, dtype=float)
        if not np.isfinite(x).all() or not np.isfinite(P).all():
          counts[mode][which]['NONFINITE_STATE_SAMPLES'] += 1
          continue
        m = metrics[mode]
        m['abs_roll_deg'].append(abs(math.degrees(x[States.NED_ORIENTATION][0])))
        m['abs_pitch_deg'].append(abs(math.degrees(x[States.NED_ORIENTATION][1])))
        m['yaw_rate_rad_s'].append(x[States.ANGULAR_VELOCITY][2])
        m['abs_gyro_bias_z_rad_s'].append(abs(x[States.GYRO_BIAS][2]))
        m['abs_device_acceleration_x_m_s2'].append(abs(x[States.ACCELERATION][0]))
        cam_rot = np.asarray(estimator.device_from_calib) @ np.asarray(msg.rot, dtype=float)
        if np.isfinite(cam_rot).all():
          m['abs_yaw_vs_fused_camera_rad_s'].append(abs(x[States.ANGULAR_VELOCITY][2]-cam_rot[2]))

    # Drop segment data before opening the next file.
    del events
  complete = (first_t is not None and all(sources[k]['android'] > 0 for k in SENSOR_FIELDS)
              and all(metrics[mode]['yaw_rate_rad_s'] for mode in estimators)
              and not quantities['out_of_order_events_skipped'])
  report = {
    'status': 'replay_finished_not_safety_validation' if complete else 'incomplete_replay_review_required',
    'scope': 'actual Python LocationEstimator.handle_log, fresh filters, chronological valid messages; not manager, native LLK or paramsd replay',
    'assumed_recorded_published_frame': args.published_frame,
    'segments': [p.parent.name for p in paths],
    'duration_s': round(last_t-first_t, 3) if first_t is not None else None,
    'warmup_excluded_from_filter_metrics_s': WARMUP_S,
    'event_counts': dict(quantities),
    'sensor_sources': {k: dict(v) for k,v in sources.items()},
    'logged_carParams_steerRatio': finite_summary(logged_cp_sr),
    'logged_liveParameters_steerRatio': finite_summary(logged_sr),
    'logged_livePose_yaw_rate_rad_s': finite_summary(logged_yaw),
    'modes': {mode: {'handler_results': {k: dict(v) for k,v in counts[mode].items()},
                     'stationary_gravity': stationary_gravity(stationary[mode]),
                     'filter_reset_calls': estimators[mode].resets,
                     'filter_metrics': {k: finite_summary(v) for k,v in metrics[mode].items()}}
              for mode in estimators},
    'limitations': [
      'Filter runs start from equal fresh states, not historical persisted state.',
      'Camera comparison is not independent ground truth: camera odometry is fused by both filters.',
      'Stopped windows are inferred from logged vEgo; gravity summary can contain vibration or slope.',
      'Logged liveParameters are observations only; no steering-ratio learner or control code is run.',
      'Native LLK and end-to-end process validity behavior require separate validation.',
    ],
  }
  if comparison is not None:
    report['learner_comparison'] = comparison.report()
    report['scope'] += '; optional learner comparison reported separately'
    report['limitations'] = [v for v in report['limitations'] if 'no steering-ratio learner' not in v]
    report['limitations'].append('Logged liveParameters remain observations only; optional read-only learner replay is reported separately.')
  print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
  main()
