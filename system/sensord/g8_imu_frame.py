"""G8 SSC frame boundary, for the earpiece-left/USB-right mount.

Raw SSC axes: +X portrait-right, +Y earpiece, +Z screen-out.
For the stated mount these are the standard sensor-message axes. Both
locationd implementations convert them to device axes using [-z, -y, -x].
Do not also transform them into device axes before publishing.
"""


def ssc_to_sensor_event(v):
  """Preserve SSC axes; the localizers own the device-frame conversion."""
  x, y, z = v
  return [x, y, z]


def sensor_event_to_device(v):
  """Reference transform used in both localizers; for offline checks only."""
  x, y, z = v
  return [-z, -y, -x]
