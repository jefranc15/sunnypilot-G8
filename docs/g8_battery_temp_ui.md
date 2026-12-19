# G8 battery and temperature display

Based on the battery widget in [avarakin/sunnypilot-G8-tracking, g8-local](https://github.com/avarakin/sunnypilot-G8-tracking/blob/f3094b0b850de2b5c6135b516bbe1f0a72efb115/selfdrive/ui/onroad/battery_status.py). Thanks to avarakin for the original feature.

The G8 display reads the phone battery percentage, pack voltage, charging/full state and max CPU/GPU thermal zone temperatures. Battery temperature is included if space permits. It displays on the offroad home header and to the left of the onroad experiment button, only when an alert-free selfdriveState has arrived. No vehicle voltage or CAN values are assumed. Missing/out-of-range data is omitted, the reader updates at most once per second and thermal zone paths refresh every 30 seconds. The display is G8-only and noninteractive. It hides rather than covering a speed or UI control if there is insufficient space.

This branch changes only UI/telemetry and tests. No firmware, GNSS, models, camera, car control, Panda safety, manager configuration, or service changes are included.

## Verification

- Run `python -m unittest discover -s selfdrive/ui/tests -p test_g8_battery_data.py -v` from the repository root in its Python environment.
- Check the home screen on a parked LG G8: compare percentages, voltage and temperatures to the matching `/sys/class/power_supply/battery/` and `/sys/class/thermal/thermal_zone*/` readings. Plug/unplug charging and verify the displayed charge state.
- In a stationary UI bench/replay environment, check the onroad HUD at the device resolution; verify it does not cover speed, experiment button or alerts. Verify the display hides when a selfdrive alert is shown. If the device has an unusual thermal-zone naming scheme, missing temperatures will be omitted. No physical-device rendering or hardware testing was performed in this review.
