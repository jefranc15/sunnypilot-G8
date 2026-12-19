#!/usr/bin/env python3
"""LG G8 clock persistence: a local last-known-time floor, not a real RTC."""
import argparse
import contextlib
import fcntl
import os
from pathlib import Path
import re
import secrets
import stat
import subprocess
import sys
import time

# The clock must be seeded from a separately verified current time.
STATE_DIR = Path("/data/g8-clock")
STATE = "last-good-time"
MIN_EPOCH = 1735689600  # 2025-01-01 UTC
MAX_EPOCH = 2208988800  # 2040-01-01 UTC; reject corrupt/extreme values
RESTORE_TOLERANCE = 60


class ClockError(Exception):
  pass


def plausible(epoch):
  return isinstance(epoch, int) and MIN_EPOCH <= epoch <= MAX_EPOCH


def parse_epoch(raw):
  if not re.fullmatch(rb"[0-9]{10}\n?", raw):
    raise ClockError("invalid saved epoch format")
  epoch = int(raw)
  if not plausible(epoch):
    raise ClockError("saved epoch outside supported range")
  return epoch


class ClockStore:
  """Check directory/file ownership; use locked directory FD and atomic replace."""

  def __init__(self, directory=STATE_DIR, owner=0):
    self.directory = directory
    self.owner = owner
    self.fd = None

  def __enter__(self):
    fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    info = os.fstat(fd)
    if info.st_uid != self.owner or info.st_mode & 0o077:
      os.close(fd)
      raise ClockError("state directory must be owned by the service owner, mode 0700")
    try:
      fcntl.flock(fd, fcntl.LOCK_EX)
    except BaseException:
      os.close(fd)
      raise
    self.fd = fd
    return self

  def __exit__(self, *_):
    os.close(self.fd)
    self.fd = None

  def read(self):
    try:
      fd = os.open(STATE, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=self.fd)
    except FileNotFoundError:
      return None
    with os.fdopen(fd, "rb") as f:
      info = os.fstat(f.fileno())
      if not stat.S_ISREG(info.st_mode) or info.st_uid != self.owner or info.st_mode & 0o077:
        raise ClockError("saved clock must be a private, owner-owned regular file")
      raw = f.read(64)
      if len(raw) == 64:
        raise ClockError("saved clock record too long")
      return parse_epoch(raw)

  def write(self, epoch):
    if not plausible(epoch):
      raise ClockError("refusing to persist implausible clock")
    name = ".last-good-time-" + secrets.token_hex(12)
    fd = os.open(name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                 0o600, dir_fd=self.fd)
    try:
      with os.fdopen(fd, "wb") as f:
        f.write(f"{epoch}\n".encode("ascii"))
        f.flush()
        os.fsync(f.fileno())
      os.replace(name, STATE, src_dir_fd=self.fd, dst_dir_fd=self.fd)
      os.fsync(self.fd)
    finally:
      with contextlib.suppress(FileNotFoundError):
        os.unlink(name, dir_fd=self.fd)


def seed(store, now):
  if not plausible(now):
    raise ClockError("current clock outside supported range; set verified current time first")
  prior = store.read()
  if prior is not None and prior > now + RESTORE_TOLERANCE:
    raise ClockError("saved clock is ahead of verified current time; review it before reseeding")
  if prior is None or now > prior:
    store.write(now)
  return max(now, prior or now)


def save(store, now):
  prior = store.read()
  if prior is None:
    raise ClockError("no seed; seed once from verified current time")
  # Never let a reboot's fallback date clobber the saved time.
  if plausible(now) and now > prior:
    store.write(now)
    return "saved", now
  return "kept", prior


def restore(store, now, set_time):
  prior = store.read()
  if prior is None:
    raise ClockError("no seed; seed once from verified current time")
  # Like avarakin's restore, no backward clock adjustment and tolerance for small differences.
  if prior > now + RESTORE_TOLERANCE:
    set_time(prior)
    return "restored", prior
  return "already_at_or_near_floor", prior


def set_system_time(epoch):
  if not plausible(epoch):
    raise ClockError("refusing to set implausible clock")
  subprocess.run(["/usr/bin/date", "-u", "-s", f"@{epoch}"], check=True)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("action", choices=("seed", "save", "restore", "status", "reseed"))
  parser.add_argument("--confirmed-current-time", action="store_true",
                      help="required for manual seed/reseed; confirm date and time independently")
  args = parser.parse_args()
  if os.geteuid() != 0:
    parser.exit(1, "run clock helper as root\n")
  if args.action in ("seed", "reseed") and not args.confirmed_current_time:
    parser.error("confirm the current time independently before seeding")
  try:
    if args.action == "seed":
      STATE_DIR.mkdir(mode=0o700, exist_ok=True)
    with ClockStore() as store:
      now = int(time.time())
      if args.action == "seed":
        print(f"seeded/retained {seed(store, now)}")
      elif args.action == "reseed":
        # Explicit recovery only, not a service action. Replaces even a bad saved floor.
        if not plausible(now):
          raise ClockError("current clock outside supported range")
        store.write(now)
        print(f"manually reseeded {now}")
      elif args.action == "save":
        action, value = save(store, now)
        print(f"{action} {value}")
      elif args.action == "restore":
        action, value = restore(store, now, set_system_time)
        print(f"{action} {value} (boot clock was {now})")
      else:
        saved = store.read()
        print(f"system_epoch={now}\nsaved_epoch={saved}\nclock_floor_only=true")
  except (ClockError, OSError, subprocess.SubprocessError) as exc:
    parser.exit(1, f"g8-clock: {exc}\n")


if __name__ == "__main__":
  main()
