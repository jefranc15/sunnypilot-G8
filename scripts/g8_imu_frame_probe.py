#!/usr/bin/env python3
"""Read-only parked, disconnected-hardware IMU frame probe.

This script subscribes to existing sensor messages only. It does not start any
service, publish messages, reset parameters or alter vehicle control.
"""
import argparse
import json
import math
import statistics
import time

def sensor_event_to_device(v):
  # Mirror the existing localizers; the standalone probe can run on the
  # baseline branch without installing the candidate publisher.
  x, y, z = v
  return [-z, -y, -x]


def summarize(samples, published_frame):
  if not samples:
    return None
  median = [statistics.median(v[i] for v in samples) for i in range(3)]
  # Legacy G8 stream already mapped SSC into device coordinates; candidate stream
  # preserves SSC axes in the standard sensor event instead.
  localizer = sensor_event_to_device(median)
  expected = median if published_frame == 'legacy-device' else localizer
  return {
    'samples': len(samples),
    'published_median_xyz': median,
    'localizer_input_median_xyz': localizer,
    'expected_device_median_xyz': expected,
    'expected_device_norm': math.sqrt(sum(v * v for v in expected)),
  }


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--seconds', type=float, default=10)
  parser.add_argument('--published-frame', choices=('legacy-device', 'ssc'), required=True,
                      help='legacy-device for original G8 source; ssc for candidate source')
  args = parser.parse_args()
  if not 2 <= args.seconds <= 60:
    parser.error('--seconds must be between 2 and 60')
  import cereal.messaging as messaging
  sm = messaging.SubMaster(['accelerometer', 'gyroscope'])
  samples = {'accelerometer': [], 'gyroscope': []}
  end = time.monotonic() + args.seconds
  while time.monotonic() < end:
    sm.update(100)
    for service, field in (('accelerometer', 'acceleration'), ('gyroscope', 'gyroUncalibrated')):
      if not sm.updated[service] or not sm.valid[service]:
        continue
      msg = sm[service]
      if str(msg.source) != 'android' or msg.which() != field:
        continue
      v = list(getattr(msg, field).v)
      if len(v) == 3 and all(math.isfinite(x) for x in v):
        samples[service].append(v)
  report = {'published_frame': args.published_frame}
  report.update({name: summarize(rows, args.published_frame) for name, rows in samples.items()})
  print(json.dumps(report, indent=2))
  if any(len(rows) < 10 for rows in samples.values()):
    raise SystemExit('Insufficient valid Android IMU data; no conclusion.')


if __name__ == '__main__':
  main()
