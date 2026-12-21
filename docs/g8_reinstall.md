# LG G8 source reinstall on AGNOS 18.2

Use an existing G8 system with the G8 vendor stack, virtual environment and systemd service already installed. Keep the vehicle and Panda disconnected. This procedure covers the source checkout only.

Before replacing a checkout, retain a private backup off the phone. Save the existing checkout including untracked files and submodules, the output of systemctl cat g8-openpilot.service, its installed unit and drop-ins, and the local /data/g8-r7-bench-*/g8_r7_bench.py publisher. Keep secrets out of Git. The repository snapshot may differ from the installed OS. Do not copy a dummy drop-in or old mounting calibration to a new installation.

For an existing installation, stop dummy mode with the old checkout first. Its stop command restarts the normal service. Then stop g8-openpilot.service. Keep the old checkout until verification succeeds.

For a fresh checkout with /data/openpilot vacant and the normal service stopped:

```bash
set -e
git clone --branch staging-tici --recurse-submodules https://github.com/jefranc15/sunnypilot-G8.git /data/openpilot
cd /data/openpilot
git submodule status --recursive
bash scripts/g8_reinstall.sh --apply
export PATH="/usr/local/venv/bin:$PATH" PYTHONPATH="$PWD" G8_AGNOS=1 CACHEDB=/data/tinygrad-cache/cache.db
python3 -m unittest discover -s scripts/dummy -p 'test_g8*.py' -v
scons -j2
```

The script checks four pinned submodules and applies the saved ION and Qualcomm compiler patches only to clean matching sources. Run with --check for a read-only audit. Inspect unexpected edits with git -C MODULE status --short and git -C MODULE diff HEAD. Untracked files, installed firmware and OS services are outside this check. A fresh checkout needs the patches again after a submodule reset.

Use scripts/dummy/g8_rear_bench.sh with the private publisher for a disconnected test. Stop dummy mode afterwards and verify that the temporary drop-in and dummy flags are gone. Normal operation requires healthy driver monitoring. The rear layout alone does not provide it. The dummy cannot verify that monitoring, actual CAN traffic, Panda firmware, mounting calibration or vehicle control works.
