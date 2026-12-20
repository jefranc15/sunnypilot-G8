#!/usr/bin/env bash
set -euo pipefail
IFS=$'\n\t'

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR"

# Keep standard sunnypilot environment, but deliberately skip Tici's
# agnos_init()/abctl/system-updater path.
export AGNOS_VERSION="${AGNOS_VERSION:-18.2}"
export PATH="/usr/local/venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export CACHEDB="/data/tinygrad-cache/cache.db"
source "$DIR/launch_env.sh"

ln -sfn "$DIR" /data/pythonpath
export PYTHONPATH="$DIR"
export G8_AGNOS=1

# Production LG G8 camera layout: IMX363 ROAD + IMX351 WIDE.
# The front/driver sensor is intentionally unused on this port. These defaults
# are inherited by camerad, modeld, selfdrived and the UI on normal car starts;
# the dummy-onroad harness no longer enables them itself.
export DISABLE_DRIVER="${DISABLE_DRIVER:-1}"
export G8_REAR_PREVIEW="${G8_REAR_PREVIEW:-1}"
export G8_WIDE_SYNC="${G8_WIDE_SYNC:-1}"

export G8_DYNAMIC_AWB_ROAD="${G8_DYNAMIC_AWB_ROAD:-1}"
export G8_ROAD_AWB_V5="${G8_ROAD_AWB_V5:-1}"

echo "=== sunnypilot G8 launcher ==="
echo "VERSION=$(cat /VERSION 2>/dev/null || true)"
echo "GIT=$(git rev-parse HEAD 2>/dev/null || true)"

cd "$DIR/system/manager"
if [ ! -f "$DIR/prebuilt" ]; then
  ./build.py
fi

exec ./manager.py
