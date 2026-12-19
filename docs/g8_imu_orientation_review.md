# G8 IMU orientation correction candidate — bench only

Base: staging-tici, battery UI commit 0a27b1c. Inspired by avarakin's [G8 locationd correction](https://github.com/avarakin/sunnypilot-G8-tracking/commit/af43d22e9f50efa6248c06449d6fa868bcbf9519).

## Source finding

The G8 SSC publisher previously transformed both accelerometer and gyro samples with `[-z, -y, -x]`. Both Python `locationd.py` and native `sunnypilot/selfdrive/locationd/locationd.cc` independently apply the same transform to incoming sensor events; the composition is identity. The fork corrected the Python consumer but did not address the same issue in the native consumer. The proposed correction instead preserves raw SSC axes at the G8 publisher; both unchanged localizers perform their normal device-coordinate conversion. The G8 mount is assumed to have its earpiece left and USB right, screen facing the cabin; physical sensor-axis/sign measurements are still required. It does not affect non-G8 sensors, CAN, Panda, controller code, steering-ratio parameters or learner settings. Old logs retain their original values.

## Validation gates

This is not a road-tested fix. Do not merge it or install it into a vehicle-connected runtime until the actual device evidence confirms the assumptions. Disconnect Panda/vehicle interface for parked bench capture; run only the sensor producer and read-only probe, not the driving stack.

1. Capture existing G8 sensor messages with the standalone `scripts/g8_imu_frame_probe.py --published-frame legacy-device` (the probe can be fetched separately from this branch). Inspect the reported localizer input and expected device axes. For a level mount the stationary specific-force vector is expected to be close to vertical, normally near -9.81 m/s² on device Z; confirm physically, rather than treating the synthetic test as hardware evidence.
2. On an isolated bench copy of the candidate branch, repeat capture with `--published-frame ssc`. Verify stationary axis, sign, scale, timestamps, sampling rates, and deliberate rotations around the three axes. Compare both localizers' observations using recorded/replay data. Verify calibration and learner behavior offline on representative, correctly labeled G8 data before any further integration.
3. `python -m unittest discover -s system/sensord/tests -p test_g8_imu_frame.py -v` covers the algebra and synthetic probe behavior; it does not substitute for real IMU validation.

The existing `paramsd.py` estimates steer ratio using calibrated yaw from `livePose`, steering angle and speed. It can restore `LiveParametersV2`, and `controlsd.py` consumes the live ratio. Consequently, the frame bug is a plausible contributor to bad learned values but cannot prove why a specific previous value changed; inspect actual CarParams/liveParameters and logs. No learner or steering-ratio changes are included.

### Physical bench follow-up

On the corrected candidate, an upright yaw capture measured +46.33° on Z, 0.999 gyro/gravity alignment, 9.812 m/s² stationary magnitude and no skipped integration intervals. The pitch capture measured +44.17° on Y and passed the existing path test. Repeated roll captures had the expected positive X sign (latest +35.41°), but the latest absolute travel fraction was 0.532 with transient pitch excursions; the original path test correctly requests repeat/review.

The additional tilt endpoint diagnostic checks roll/pitch separately using stationary accelerometer endpoints and sequential quaternion integration of the gyro (including the final hold). The starting orientation, endpoint stillness, timestamp coverage, magnitude, sign, off-axis net rotation and gravity agreement are all checked. This does not relax or override the existing path result. It is diagnostic-only; the candidate publisher and both localizers are unchanged. A gravity endpoint cannot independently observe rotation about gravity itself. Actual endpoint samples are still needed, and successful bench tests do not replace offline localizer replay or vehicle safety validation.

### Roll endpoint evidence and localizer A/B replay

The subsequent physical roll test on the isolated candidate had a +27.10° net gyro rotation, +27.67° gravity-projected tilt, 0.30° gyro/gravity endpoint error, 3.80° net off-axis rotation, and zero skipped intervals. Its independent endpoint test passed; the movement-path result remains repeat/review (0.619 travel fraction). Together with the earlier pitch/yaw tests, this supports the candidate frame on the bench, not a vehicle deployment.

`scripts/g8_imu_localizer_replay.py --published-frame legacy-device <consecutive local rlog files>` reconstructs each published frame in memory from a known legacy G8 log and feeds two fresh Python LocationEstimator instances in chronological order. It reads recorded camera odometry, calibration and car state as well as Android accelerometer and gyro messages. It reports handler results, estimated pose summaries, stopped gravity and historical carParams/liveParameters values. This is not a full managed-process replay, native LLK replay, or learner replay. It never starts the driving stack, writes Params, republishes messages, or rewrites the log files. Only the replay's harness has been tested with mock events/filter in the development environment; the actual compiled estimator and rlog schema must be exercised on the G8. Use the same installed virtual environment with Panda disconnected. Confirm the logs were recorded before the candidate correction was installed.
