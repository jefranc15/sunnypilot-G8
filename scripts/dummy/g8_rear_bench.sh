#!/bin/bash
# Disconnected G8 only. Usage: bash scripts/dummy/g8_rear_bench.sh /data/g8-r7-bench-.../g8_r7_bench.py [km/h] [--wide-sync]
set -euo pipefail
cd /data/openpilot
export PATH="/usr/local/venv/bin:$PATH" PYTHONPATH="$PWD" G8_AGNOS=1 CACHEDB=/data/tinygrad-cache/cache.db
publisher=${1:?Specify the verified R7 dummy publisher}
speed=${2:-15}
sync_args=()
if [[ $# -gt 2 ]]; then
  [[ $# == 3 && "$3" == --wide-sync ]] || exit 1
  sync_args+=(--wide-sync)
fi
[[ -f /G8 && -f "$publisher" && ! -e /run/g8-dummy-set ]] || { echo "Check /G8, publisher and pending SET request"; exit 1; }
[[ $(realpath "$publisher") =~ ^/data/g8-r7-bench-[a-zA-Z0-9_-]+/g8_r7_bench\.py$ ]] || exit 1
grep -q 'G8_DUMMY_DNGA_YARIS_CROSS_V11_R7' "$publisher"
grep -q 'bench_frames(msgs)' "$publisher"
python3 -c 'import sys; sys.exit(0 if 0 <= float(sys.argv[1]) <= 100 else 1)' "$speed"
python3 -m unittest discover -s scripts/dummy -p 'test_g8_rear.py' -v
unit=g8-openpilot.service
launcher=scripts/dummy/g8_dummy_onroad.py
manifest=selfdrive/modeld/models/driving_tinygrad.pkl.chunkmanifest
sudo -v
if systemctl is-active --quiet "$unit"; then
  pid=$(systemctl show "$unit" -p MainPID --value)
  if ! sudo grep -zqx 'NOBOARD=1' "/proc/$pid/environ"; then
    echo "Stop the normal service first. The physical Panda must be disconnected."
    exit 1
  fi
fi
backup=$(mktemp -d /data/g8-before-rear-XXXXXXXX)
echo "Preserving existing binaries in $backup"
cp -p --parents system/camerad/camerad selfdrive/modeld/models/driving_tinygrad.pkl.chunk* "$backup/"
sudo systemctl stop "$unit"
# Keep the previous dummy drop-in until compilation and model verification both succeed.
scons -j2 system/camerad/camerad "$manifest"
GMMU=0 python3 - <<'PY'
import pickle
from openpilot.common.file_chunker import read_file_chunked
from openpilot.selfdrive.modeld.helpers import modeld_pkl_path
jits = pickle.loads(read_file_chunked(modeld_pkl_path(False)))
for key in ((2016, 1136), "run_policy"):
  if not callable(jits.get(key)):
    raise SystemExit(f"Rebuilt model lacks callable {key}")
print("G8 model warp and policy verified")
PY
sudo -v
# Do not pass camera-mode flags here: ROAD+WIDE and R9.3 synchronization
# must come from the normal launch_g8.sh production environment.
python3 "$launcher" start --rear-publisher "$publisher" --speed-kph "$speed"
sleep 25
systemctl is-active --quiet g8-dummy-onroad.service
pid=$(systemctl show "$unit" -p MainPID --value)
for setting in NOBOARD=1 DISABLE_DRIVER=1 G8_REAR_PREVIEW=1 G8_WIDE_SYNC=1 G8_DUMMY_ALLOW_ONROAD=1 G8_AGNOS=1; do
  sudo grep -zqx "$setting" "/proc/$pid/environ" || { echo "Missing live G8 setting: $setting"; exit 1; }
done
if grep -Eq 'G8_REAR_PREVIEW|G8_WIDE_SYNC|DISABLE_DRIVER' /run/systemd/system/g8-openpilot.service.d/90-dummy-honda-e.conf; then
  echo "REFUSING: dummy drop-in is injecting production camera settings"
  exit 1
fi
python3 scripts/dummy/check_g8_rear.py
cat /run/g8-dummy-onroad/wide-sync
