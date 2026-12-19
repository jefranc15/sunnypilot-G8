#!/usr/bin/env bash
# Isolated sensor-only bench. Never starts the driving stack or changes checkout.
set -euo pipefail
cd /data/openpilot
if systemctl is-active --quiet g8-openpilot; then
  echo 'Stop g8-openpilot with Panda physically disconnected before using this bench.' >&2
  exit 1
fi
if pgrep -af '[g]8_ssc|[s]ensord|/tmp/[g]8-imu-bench\.'; then
  echo 'An existing sensor or bench process may be running. Wait until it exits.' >&2
  exit 1
fi
REF=origin/g8-imu-orientation-review
BENCH=$(mktemp -d /tmp/g8-imu-bench.XXXXXX)
for FILE in g8_ssc.py g8_imu_frame.py; do
  git show "$REF:system/sensord/$FILE" > "$BENCH/$FILE"
done
git show "$REF:scripts/g8_imu_motion_probe.py" > "$BENCH/motion_probe.py"
timeout -k 3s 180s python3 -u - "$BENCH" > "$BENCH/publisher.log" 2>&1 <<'PY' &
import sys
import importlib.util
from pathlib import Path

root = Path(sys.argv[1])

def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module

load('openpilot.system.sensord.g8_imu_frame', root / 'g8_imu_frame.py')
load('g8_ssc_candidate', root / 'g8_ssc.py').run_g8_ssc_sensord()
PY
PID=$!
cleanup() {
  kill "$PID" 2>/dev/null || true
  wait "$PID" 2>/dev/null || true
  printf '\nPublisher diagnostic log (%s/publisher.log):\n' "$BENCH"
  cat "$BENCH/publisher.log"
}
trap cleanup EXIT
sleep 8
if ! kill -0 "$PID" 2>/dev/null; then
  echo 'Bench publisher failed to start.' >&2
  exit 1
fi
python3 "$BENCH/motion_probe.py" --axis "${1:-yaw}"
