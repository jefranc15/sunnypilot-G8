"""Read-only LG G8 battery and thermal data for the UI.

Adapted from avarakin/sunnypilot-G8-tracking (g8-local).
Linux sysfs reports microvolts, millidegrees (thermal zones), and
deci-degrees (battery). Unavailable values are never reported as zero.
"""
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path


def is_g8() -> bool:
  return os.path.isdir('/opt/lg-android/vendor') or os.environ.get('G8_AGNOS') == '1'


def _read(path: Path) -> str:
  try:
    return path.read_text().strip()
  except (OSError, UnicodeError):
    return ''


def _numeric(path: Path, scale: float, lo: float, hi: float) -> float | None:
  try:
    value = int(_read(path)) / scale
  except ValueError:
    return None
  return value if lo <= value <= hi else None


@dataclass(frozen=True)
class BatteryData:
  percent: int | None = None
  volts: float | None = None
  status: str = ''
  cpu_c: float | None = None
  gpu_c: float | None = None
  battery_c: float | None = None

  def battery_text(self) -> str:
    parts = []
    if self.percent is not None:
      parts.append(f'{self.percent}%')
    if self.volts is not None:
      parts.append(f'{self.volts:.2f} V')
    if self.status in ('Charging', 'Full'):
      parts.append('CHG' if self.status == 'Charging' else 'FULL')
    return '  '.join(parts)

  def temperature_text(self, include_battery=True) -> str:
    parts = []
    for label, value in (('CPU', self.cpu_c), ('GPU', self.gpu_c), ('BAT', self.battery_c)):
      if value is not None and (label != 'BAT' or include_battery):
        parts.append(f'{label} {value:.0f}°C')
    return '  '.join(parts)


class BatteryDataReader:
  def __init__(self, sys_root: Path = Path('/sys'), clock=time.monotonic):
    self.root = sys_root
    self.clock = clock
    self.last_read = float('-inf')
    self.last_scan = float('-inf')
    self.data = BatteryData()
    self.cpu_zones: list[Path] = []
    self.gpu_zones: list[Path] = []

  def _scan_zones(self):
    self.cpu_zones.clear()
    self.gpu_zones.clear()
    try:
      zones = list((self.root / 'class/thermal').glob('thermal_zone*'))
    except OSError:
      return
    for zone in zones:
      name = _read(zone / 'type').lower()
      if name.startswith('cpu-') and name.endswith('-usr'):
        self.cpu_zones.append(zone / 'temp')
      elif name.startswith('gpuss-') and name.endswith('usr'):
        self.gpu_zones.append(zone / 'temp')

  @staticmethod
  def _max_temp(paths):
    temps = [_numeric(path, 1000, -40, 150) for path in paths]
    return max((v for v in temps if v is not None), default=None)

  def read(self) -> BatteryData:
    now = self.clock()
    if now - self.last_read < 1.0:
      return self.data
    self.last_read = now
    if now - self.last_scan >= 30.0:
      self._scan_zones()
      self.last_scan = now
    battery = self.root / 'class/power_supply/battery'
    percent = _numeric(battery / 'capacity', 1, 0, 100)
    self.data = BatteryData(
      percent=int(percent) if percent is not None else None,
      volts=_numeric(battery / 'voltage_now', 1e6, 2, 6),
      status=_read(battery / 'status'),
      cpu_c=self._max_temp(self.cpu_zones),
      gpu_c=self._max_temp(self.gpu_zones),
      battery_c=_numeric(battery / 'temp', 10, -40, 100),
    )
    return self.data


@dataclass(frozen=True)
class BatteryLayout:
  lines: tuple[str, ...]
  font_size: int
  width: int
  height: int
  icon_width: int


def fit_layout(data, width, height, measure):
  """Select a bounded layout, or return None when there is no safe space."""
  battery = data.battery_text()
  temps = data.temperature_text()
  if not battery and not temps:
    return None
  if width < 160 or height < 44:
    return None
  # Keep battery, CPU and GPU visible when they fit; optional pack temperature
  # may be omitted only after trying every supported font size with it.
  for temp_text in dict.fromkeys((temps, data.temperature_text(include_battery=False))):
    rows = tuple(t for t in (battery, temp_text) if t)
    if not rows:
      continue
    for font_size in (30, 26, 24):
      for lines in (('  |  '.join(rows),), rows):
        icon_width = 48 if data.percent is not None else 0
        w = math.ceil(max(measure(line, font_size) for line in lines) + 32 + icon_width)
        h = len(lines) * (font_size + 4) + 16
        if w <= width and h <= height:
          return BatteryLayout(lines, font_size, w, h, icon_width)
  return None
