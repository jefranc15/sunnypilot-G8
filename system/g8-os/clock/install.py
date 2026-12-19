#!/usr/bin/env python3
"""Install/uninstall only G8 clock persistence; does not start openpilot."""
import argparse
import contextlib
from datetime import datetime, timezone
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile

SRC = Path(__file__).resolve().parent
HELPER_DIR = Path("/etc/g8-clock-persist")
UNIT_DIR = Path("/etc/systemd/system")
RESTORE = "g8-clock-persist-restore.service"
SAVE = "g8-clock-persist-save.service"
TIMER = "g8-clock-persist-save.timer"
FILES = {"clock.py": HELPER_DIR / "clock.py", **{name: UNIT_DIR / name for name in (RESTORE, SAVE, TIMER)}}
MARKER = "LG G8 clock persistence"


def run(*argv):
  print("+", *argv, flush=True)
  return subprocess.run(argv, check=True)


def systemctl_active(unit):
  return subprocess.run(["systemctl", "is-active", "--quiet", unit]).returncode == 0


def validate_existing(path):
  if not path.exists() and not path.is_symlink():
    return
  info = path.lstat()
  if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
    raise RuntimeError(f"refusing to modify unexpected file: {path}")
  if MARKER not in path.read_text():
    raise RuntimeError(f"refusing to overwrite unrelated file: {path}")


def copy_atomic(src, dst):
  with tempfile.NamedTemporaryFile(dir=dst.parent, delete=False) as tmp:
    tmp_path = Path(tmp.name)
    try:
      tmp.write(src.read_bytes())
      tmp.flush()
      os.fchmod(tmp.fileno(), 0o644)
      os.fsync(tmp.fileno())
      os.replace(tmp_path, dst)
    finally:
      with contextlib.suppress(FileNotFoundError):
        tmp_path.unlink()


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  group = parser.add_mutually_exclusive_group(required=True)
  group.add_argument("--seed-from-current-time", action="store_true",
                     help="confirm current date/time is correct before first install or update")
  group.add_argument("--uninstall", action="store_true", help="remove services, retain saved time")
  args = parser.parse_args()
  if os.geteuid() != 0:
    parser.error("run with sudo /usr/bin/python3 -I")
  try:
    load = subprocess.check_output(["systemctl", "show", "-p", "LoadState", "--value", "g8-openpilot.service"], text=True).strip()
    if load != "loaded":
      raise RuntimeError("g8-openpilot.service was not found; this installer is for LG G8 AGNOS")
    if systemctl_active("g8-openpilot.service"):
      raise RuntimeError("stop g8-openpilot.service with the Panda physically disconnected before installation/uninstallation")
    for dst in FILES.values():
      validate_existing(dst)
    if args.uninstall:
      run("systemctl", "disable", "--now", TIMER, RESTORE)
      for dst in FILES.values():
        dst.unlink(missing_ok=True)
      run("systemctl", "daemon-reload")
      print("Removed clock services; retained /data/g8-clock/last-good-time.")
      return

    if systemctl_active("g8-clock-restore.service") or subprocess.run(
        ["systemctl", "is-enabled", "--quiet", "g8-clock-restore.service"]).returncode == 0:
      raise RuntimeError("existing avarakin g8-clock-restore.service detected; review it before installing a second restore service")
    print("Verified current time (UTC):", datetime.now(timezone.utc).isoformat(), flush=True)
    # Seed explicitly before enabling any services; no network or GPS is used.
    run("/usr/bin/python3", "-I", str(SRC / "clock.py"), "seed", "--confirmed-current-time")
    HELPER_DIR.mkdir(mode=0o755, exist_ok=True)
    info = HELPER_DIR.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
      raise RuntimeError("unsafe helper destination directory")
    for name, dst in FILES.items():
      copy_atomic(SRC / name, dst)
    run("systemctl", "daemon-reload")
    run("systemctl", "enable", "--now", RESTORE, TIMER)
    run("systemctl", "start", SAVE)
    run("/usr/bin/python3", "-I", str(FILES["clock.py"]), "status")
    print("Installed. No reboot requested; g8-openpilot remains stopped.")
  except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
    parser.exit(1, f"g8 clock install: {exc}\n")


if __name__ == "__main__":
  main()
