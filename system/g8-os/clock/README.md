# LG G8 clock persistence (AGNOS)

Adapted from avarakin's [last-known-time restoration approach](https://github.com/avarakin/sunnypilot-G8-tracking/commit/21b6e03a1da79fb981cb02f2a2865f0ab3f70a85). The implementation is intentionally separate from the fork's full OS customization installer, battery logger, GPS clock helper and HTTPS bootstrap.

When the G8 loses its reliable wall-clock value across a restart, persist the last known time to private root-owned `/data/g8-clock/last-good-time`. At boot the restore unit waits for local filesystems/G8 storage initialization, then advances the time to that saved value if the boot clock is more than 60 seconds behind. The timer saves current time once per minute using monotonic systemd intervals, and the restore service saves at orderly shutdown before storage is unmounted. Writes are atomic and flushed; a wrong older boot date cannot overwrite a newer saved value. Values must be in the range 2025–2040 UTC.

This is a clock **floor**, not a battery-backed RTC: the clock does not know how long the device was powered off. After a short reboot the estimate should be close to the saved time; after a long power-off it will lag by that duration until a trusted time source synchronizes it. A seed must be checked independently against an accurate clock. This solution does not claim that a plausible wall time is automatically accurate and cannot identify an arbitrary future-but-plausible clock jump. Existing trusted network synchronization is left unchanged; no insecure HTTP/HTTPS time fetching, GPS changes, sudoers rules, or RTC device manipulation are installed.

## Install just the clock feature

With the Panda physically disconnected, stop openpilot and confirm the device's current date **and time** are correct (e.g. after existing network synchronization). Run the installer only on a parked/disconnected G8:

```bash
sudo systemctl stop g8-openpilot.service
date
date -u
sudo /usr/bin/python3 -I system/g8-os/clock/install.py --seed-from-current-time
```

The installer checks that the LG G8 service exists and is stopped, avoids overwriting unrelated files, seeds the clock, installs three dedicated systemd units and a root-owned helper under `/etc/g8-clock-persist`, then enables the restore unit and save timer. It does not start openpilot or reboot. If the older avarakin clock-restore service is active/enabled, the installer refuses to stack another on it. A system partition that is read-only will need a supported AGNOS installation path; the installer does not remount it.

To install clock files from a fetched branch without changing the active openpilot checkout, extract only the clock directory to a new temporary directory:

```bash
git fetch origin staging-tici
CLOCK_STAGE="$(mktemp -d)"
git archive origin/staging-tici system/g8-os/clock | tar -x -C "$CLOCK_STAGE"
sudo /usr/bin/python3 -I "$CLOCK_STAGE/system/g8-os/clock/install.py" --seed-from-current-time
```

## Verification

```bash
sudo /usr/bin/python3 -I /etc/g8-clock-persist/clock.py status
systemctl list-timers g8-clock-persist-save.timer --no-pager
systemctl status g8-clock-persist-restore.service --no-pager
```

If current time has been independently verified, stop openpilot and leave Panda disconnected; reboot once with network unavailable to validate restoration. Do not manually roll the clock backward as a test on the device. After reconnecting SSH:

```bash
date
sudo journalctl -b -u g8-clock-persist-restore.service -u g8-clock-persist-save.service --no-pager
sudo /usr/bin/python3 -I /etc/g8-clock-persist/clock.py status
```

Expected: boot date near the last saved time rather than the old firmware date, periodic timer active. Reconnect a trusted time source to correct elapsed time. The saved file persists under /data; systemd units/helper in /etc may need reinstallation after an AGNOS reflash/OS update.

If the stored time was accidentally set into the future, independently verify and correct the system clock, then with Panda disconnected and openpilot stopped explicitly reseed it:

```bash
sudo /usr/bin/python3 -I /etc/g8-clock-persist/clock.py reseed --confirmed-current-time
```

Uninstall with the original installer (with openpilot stopped and Panda disconnected):

```bash
sudo /usr/bin/python3 -I system/g8-os/clock/install.py --uninstall
```

This keeps the saved time file for review. No other service is modified.

## Tests

```bash
python3 -m unittest discover -s system/g8-os/clock/tests -v
systemd-analyze verify system/g8-os/clock/g8-clock-persist-{restore,save}.service system/g8-os/clock/g8-clock-persist-save.timer
```

Tests use temporary state directories and mocked time-setting calls; neither adjusts the host clock nor starts services. Device-side boot testing remains necessary.
