#!/usr/bin/env python3
"""Read-only G8 motion probe for isolated sensor-only bench testing.

Use the corrected SSC publisher in its separate bench process. Nothing here
starts a daemon, publishes a message or accesses vehicle controls.
"""
import argparse
import json
import math
import statistics
import time

AXES = ('roll_X', 'pitch_Y', 'yaw_Z')
MOVES = (
  ('roll', 'Roll: tilt the USB/right edge DOWN, around the forward-facing camera axis.', 0),
  ('pitch', 'Pitch: tilt the back camera aim UP, keeping both side edges level.', 1),
  ('yaw', 'Yaw: turn the back camera aim RIGHT around the vertical axis.', 2),
)


def to_device(v):
  return [-v[2], -v[1], -v[0]]


def analyze(baseline, motion, expected_axis):
  if len(baseline) < 50 or len(motion) < 100:
    return {'status': 'insufficient_samples', 'baseline_samples': len(baseline), 'motion_samples': len(motion)}
  bias = [statistics.median(v[i+1] for v in baseline) for i in range(3)]
  angle = [0.0] * 3
  travel = [0.0] * 3
  valid_seconds = 0.0
  invalid_intervals = 0
  peak = [0.0] * 3
  for first, second in zip(motion, motion[1:]):
    dt = (second[0] - first[0]) / 1e9
    if not 0 < dt <= 0.1:
      invalid_intervals += 1
      continue
    valid_seconds += dt
    for i in range(3):
      a, b = first[i+1] - bias[i], second[i+1] - bias[i]
      angle[i] += (a + b) * 0.5 * dt
      travel[i] += (abs(a) + abs(b)) * 0.5 * dt
      peak[i] = max(peak[i], abs(a), abs(b))
  signed_deg = [math.degrees(x) for x in angle]
  travel_deg = [math.degrees(x) for x in travel]
  total = sum(travel_deg)
  fraction = travel_deg[expected_axis] / total if total else 0.0
  span = (motion[-1][0] - motion[0][0]) / 1e9
  consistent = (span > 0 and valid_seconds / span >= .95 and fraction >= .70 and
                20 <= signed_deg[expected_axis] <= 120 and
                max(abs(signed_deg[i]) for i in range(3) if i != expected_axis) <= 20)
  return {'status': 'consistent' if consistent else 'repeat_or_review',
          'expected_positive_axis': AXES[expected_axis], 'baseline_samples': len(baseline),
          'motion_samples': len(motion), 'sensor_time_span_s': round(span, 3),
          'valid_integration_s': round(valid_seconds, 3), 'skipped_intervals': invalid_intervals,
          'bias_rad_s': dict(zip(AXES, bias)),
          'signed_integrated_deg': dict(zip(AXES, (round(x, 2) for x in signed_deg))),
          'absolute_integrated_deg': dict(zip(AXES, (round(x, 2) for x in travel_deg))),
          'peak_rad_s': dict(zip(AXES, (round(x, 3) for x in peak))),
          'expected_axis_travel_fraction': round(fraction, 3)}


def norm(v):
  return math.sqrt(sum(x*x for x in v))


def dot(a, b):
  return sum(x*y for x, y in zip(a, b))


def median_vec(rows):
  return [statistics.median(row[i+1] for row in rows) for i in range(3)]


def angle_between(a, b):
  mag = norm(a) * norm(b)
  if mag == 0:
    return None
  return math.degrees(math.acos(max(-1.0, min(1.0, dot(a, b) / mag))))



def orientation_precheck(accel):
  if len(accel) < 50:
    return {'status': 'insufficient_samples', 'samples': len(accel)}
  a = median_vec(accel)
  a_norm = norm(a)
  if not 8.5 <= a_norm <= 11:
    return {'status': 'gravity_magnitude_outside_bench_range', 'device_xyz_m_s2': a, 'norm_m_s2': a_norm}
  down = [-v / a_norm for v in a]
  tilt = angle_between(down, [0, 0, 1])
  return {'status': 'upright' if tilt <= 15 else 'not_in_expected_device_frame',
          'device_xyz_m_s2': a, 'norm_m_s2': round(a_norm, 3),
          'down_unit_xyz': [round(x, 4) for x in down], 'initial_device_z_tilt_deg': round(tilt, 2)}


def gravity_check(before, motion, after, gyro_report):
  """Cross-check a slow yaw turn using stationary gravity before and after."""
  counts = {'before': len(before), 'motion': len(motion), 'after': len(after)}
  if min(counts.values()) < 50 or 'signed_integrated_deg' not in gyro_report:
    return {'status': 'insufficient_data', 'accelerometer_samples': counts}
  first, last = median_vec(before), median_vec(after)
  first_norm, last_norm = norm(first), norm(last)
  stable_magnitude = all(8.5 <= val <= 11 for val in (first_norm, last_norm))
  if not stable_magnitude:
    return {'status': 'gravity_magnitude_outside_bench_range', 'before_xyz': first, 'after_xyz': last,
            'before_norm': first_norm, 'after_norm': last_norm, 'accelerometer_samples': counts}
  down = [-v / first_norm for v in first]
  tilt = angle_between(first, last)
  motion_tilts = sorted(angle_between(first, row[1:]) for row in motion if norm(row[1:]) > 2)
  tilt_p90 = motion_tilts[min(len(motion_tilts)-1, int(.9*len(motion_tilts)))] if motion_tilts else 180.0
  angle = [gyro_report['signed_integrated_deg'][axis] for axis in AXES]
  magnitude = norm(angle)
  vertical = dot(angle, down)
  signed_alignment = vertical / magnitude if magnitude else 0.0
  upright = angle_between(down, [0, 0, 1]) <= 15
  if magnitude < 20:
    status = 'insufficient_rotation'
  elif tilt > 10 or tilt_p90 > 15:
    status = 'gravity_changed_motion_not_pure_yaw'
  elif abs(signed_alignment) < .7:
    status = 'stable_gravity_gyro_axis_disagrees'
  elif signed_alignment < 0:
    status = 'vertical_rotation_opposite_sign'
  elif not upright:
    status = 'vertical_rotation_but_device_not_upright'
  else:
    status = 'consistent_vertical_rotation'
  return {'status': status, 'accelerometer_samples': counts,
          'before_device_xyz_m_s2': first, 'after_device_xyz_m_s2': last,
          'before_norm_m_s2': round(first_norm, 3), 'after_norm_m_s2': round(last_norm, 3),
          'down_unit_xyz': [round(x, 4) for x in down], 'initial_device_z_tilt_deg': round(angle_between(down, [0, 0, 1]), 2),
          'gravity_direction_change_deg': round(tilt, 2), 'motion_gravity_tilt_p90_deg': round(tilt_p90, 2),
          'gyro_signed_integral_deg': angle, 'gyro_projection_on_down_deg': round(vertical, 2),
          'gyro_signed_alignment_with_down': round(signed_alignment, 3)}



def cross(a, b):
  return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def quat_multiply(a, b):
  av, bv = a[1:], b[1:]
  c = cross(av, bv)
  return [a[0]*b[0]-dot(av, bv), *[a[0]*bv[i]+b[0]*av[i]+c[i] for i in range(3)]]


def integrate_attitude(rows, bias):
  """Integrate body rates as successive rotations, not component-wise angles."""
  q = [1., 0., 0., 0.]
  valid, skipped = 0., 0
  for first, second in zip(rows, rows[1:]):
    dt = (second[0] - first[0]) / 1e9
    if not 0 < dt <= .1:
      skipped += 1
      continue
    rate = [(first[i+1] + second[i+1])*.5 - bias[i] for i in range(3)]
    speed = norm(rate)
    if speed:
      half = .5 * speed * dt
      dq = [math.cos(half), *[x * math.sin(half) / speed for x in rate]]
      q = quat_multiply(q, dq)
      qnorm = norm(q)
      q = [x / qnorm for x in q]
    valid += dt
  return q, valid, skipped


def p90(values):
  values = sorted(values)
  return values[min(len(values)-1, int(.9*len(values)))] if values else float('inf')


def tilt_endpoint_check(baseline, motion, final, axis):
  """Independent gravity endpoint check for roll/pitch; does not change path verdict."""
  if axis not in (0, 1):
    raise ValueError('gravity endpoint check only observes roll and pitch')
  counts = {phase: {name: len(rows) for name, rows in records.items()}
            for phase, records in (('before', baseline), ('motion', motion), ('after', final))}
  if any(v < 50 for phase in counts.values() for v in phase.values()):
    return {'status': 'insufficient_data', 'samples': counts}
  first, last = median_vec(baseline['accelerometer']), median_vec(final['accelerometer'])
  first_norm, last_norm = norm(first), norm(last)
  if not all(8.5 <= v <= 11 for v in (first_norm, last_norm)):
    return {'status': 'gravity_magnitude_outside_bench_range', 'samples': counts}
  down, end = [-x/first_norm for x in first], [-x/last_norm for x in last]
  initial_tilt = angle_between(down, [0, 0, 1])
  bias = median_vec(baseline['gyroscope'])
  gyro_still = [p90(norm([row[i+1]-bias[i] for i in range(3)]) for row in records['gyroscope'])
                for records in (baseline, final)]
  accel_still = [p90(norm([row[i+1]-center[i] for i in range(3)]) for row in records['accelerometer'])
                 for records, center in ((baseline, first), (final, last))]
  # Preserve the final hold as part of the time integral. A timestamp gap is a failure, not a zero-rate assumption.
  rows = motion['gyroscope'] + final['gyroscope']
  q, valid, skipped = integrate_attitude(rows, bias)
  span = (rows[-1][0]-rows[0][0])/1e9
  # q maps the current device frame into the initial one. Gravity in the final
  # device frame is q^{-1} * initial_gravity * q.
  qi = [q[0], *[-v for v in q[1:]]]
  predicted = quat_multiply(quat_multiply(qi, [0., *down]), q)[1:]
  mismatch = angle_between(predicted, end)
  if q[0] < 0:
    q = [-v for v in q]
  qv = norm(q[1:])
  rotation_deg = [math.degrees(2*math.atan2(qv, q[0]))*v/qv if qv else 0. for v in q[1:]]
  unit = [float(i == axis) for i in range(3)]
  projected_angle = math.degrees(math.atan2(-dot(unit, cross(down, end)),
                                            dot(down, end)-down[axis]*end[axis]))
  off_axis = norm([angle for i, angle in enumerate(rotation_deg) if i != axis])
  axis_component_change = abs(end[axis]-down[axis])
  if initial_tilt > 15:
    status = 'not_in_expected_device_frame'
  elif max(gyro_still) > .08 or max(accel_still) > .6:
    status = 'unstable_stationary_endpoints'
  elif skipped or span <= 0 or valid/span < .98:
    status = 'incomplete_gyro_integration'
  elif not (20 <= projected_angle <= 70 and 20 <= rotation_deg[axis] <= 70):
    status = 'unexpected_tilt_direction_or_magnitude'
  elif off_axis > 15 or axis_component_change > .15:
    status = 'endpoint_rotation_not_axis_dominant'
  elif mismatch > 8 or abs(projected_angle-rotation_deg[axis]) > 8:
    status = 'gyro_gravity_endpoint_disagree'
  else:
    status = 'consistent_tilt_endpoint'
  return {'status': status, 'samples': counts, 'expected_axis': AXES[axis],
          'initial_device_z_tilt_deg': round(initial_tilt, 2),
          'before_device_xyz_m_s2': first, 'after_device_xyz_m_s2': last,
          'before_norm_m_s2': round(first_norm, 3), 'after_norm_m_s2': round(last_norm, 3),
          'stationary_gyro_p90_rad_s': [round(v, 3) for v in gyro_still],
          'stationary_accel_deviation_p90_m_s2': [round(v, 3) for v in accel_still],
          'gyro_net_rotation_vector_deg': dict(zip(AXES, [round(v, 2) for v in rotation_deg])),
          'gravity_projected_tilt_deg': round(projected_angle, 2),
          'gyro_gravity_endpoint_error_deg': round(mismatch, 2),
          'net_off_axis_rotation_deg': round(off_axis, 2),
          'gravity_axis_component_change': round(axis_component_change, 3),
          'gyro_integration_span_s': round(span, 3), 'gyro_skipped_intervals': skipped}


def capture(sm, seconds):
  records = {'accelerometer': [], 'gyroscope': []}
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    sm.update(100)
    for service, field in (('accelerometer', 'acceleration'), ('gyroscope', 'gyroUncalibrated')):
      if not sm.updated[service] or not sm.valid[service]:
        continue
      msg = sm[service]
      if str(msg.source) != 'android' or msg.which() != field:
        continue
      v = list(getattr(msg, field).v)
      if msg.timestamp > 0 and len(v) == 3 and all(math.isfinite(x) for x in v):
        records[service].append((msg.timestamp, *to_device(v)))
  return records

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--axis', choices=('roll', 'pitch', 'yaw', 'all'), default='all')
  args = parser.parse_args()
  import cereal.messaging as messaging
  sm = messaging.SubMaster(['accelerometer', 'gyroscope'])
  results = {}
  for key, instruction, axis in MOVES:
    if args.axis not in ('all', key):
      continue
    print(f'\n{instruction}\nStart in normal landscape orientation, earpiece left. Rotate once by about 45 degrees; do not return until STOP.', flush=True)
    input('Press Enter when ready; keep still for two seconds. ')
    baseline = capture(sm, 2)
    precheck = orientation_precheck(baseline['accelerometer'])
    print('Orientation precheck:', json.dumps(precheck, indent=2), flush=True)
    if precheck['status'] != 'upright':
      print('STOP: no motion test performed. Verify the physical mounting orientation; do not change axes to force a pass.', flush=True)
      results[key] = {'status': 'orientation_precheck_failed', 'orientation_precheck': precheck}
      continue
    print('MOVE NOW (then hold until STOP)', flush=True)
    motion = capture(sm, 6)
    print('HOLD in the rotated position for another two seconds.', flush=True)
    final = capture(sm, 2)
    print('STOP. You may return to the original orientation.', flush=True)
    results[key] = analyze(baseline['gyroscope'], motion['gyroscope'], axis)
    if key == 'yaw':
      results[key]['gravity_cross_check'] = gravity_check(baseline['accelerometer'], motion['accelerometer'], final['accelerometer'], results[key])
    else:
      results[key]['gravity_endpoint_check'] = tilt_endpoint_check(baseline, motion, final, axis)
    print(json.dumps(results[key], indent=2))
  print('\nCombined results:')
  print(json.dumps(results, indent=2))


if __name__ == '__main__':
  main()
