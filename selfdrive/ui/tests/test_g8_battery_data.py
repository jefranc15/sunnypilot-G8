import tempfile
import unittest
from pathlib import Path
from openpilot.selfdrive.ui.onroad.g8_battery_data import BatteryData, BatteryDataReader, fit_layout


class TestG8BatteryData(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.root = Path(self.temp.name)
    self.now = 0.0
    self.reader = BatteryDataReader(self.root, lambda: self.now)

  def put(self, path, value):
    p = self.root / path
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(str(value))

  def test_missing(self):
    self.assertEqual(self.reader.read(), BatteryData())

  def test_battery_and_thermal(self):
    self.put('class/power_supply/battery/capacity', 76)
    self.put('class/power_supply/battery/voltage_now', 4080000)
    self.put('class/power_supply/battery/status', 'Charging')
    self.put('class/power_supply/battery/temp', 365)
    for i, kind, temp in ((0, 'cpu-0-usr', 45000), (1, 'cpu-1-usr', 52000), (2, 'gpuss-0-usr', 49000)):
      self.put(f'class/thermal/thermal_zone{i}/type', kind)
      self.put(f'class/thermal/thermal_zone{i}/temp', temp)
    d = self.reader.read()
    self.assertEqual(d.battery_text(), '76%  4.08 V  CHG')
    self.assertEqual(d.temperature_text(), 'CPU 52°C  GPU 49°C  BAT 36°C')
    self.assertEqual(d.temperature_text(False), 'CPU 52°C  GPU 49°C')

  def test_refresh_and_invalid(self):
    self.put('class/power_supply/battery/capacity', 10)
    self.assertEqual(self.reader.read().percent, 10)
    self.put('class/power_supply/battery/capacity', 'invalid')
    self.now = 0.9
    self.assertEqual(self.reader.read().percent, 10)
    self.now = 1.0
    self.assertIsNone(self.reader.read().percent)
    self.put('class/power_supply/battery/capacity', 110)
    self.put('class/power_supply/battery/voltage_now', '999')
    self.now = 2.0
    self.assertIsNone(self.reader.read().percent)
    self.assertIsNone(self.reader.read().volts)

  def test_late_zone_discovery(self):
    self.assertIsNone(self.reader.read().gpu_c)
    self.put('class/thermal/thermal_zone0/type', 'gpuss-0-usr')
    self.put('class/thermal/thermal_zone0/temp', 51000)
    self.now = 30.0
    self.assertEqual(self.reader.read().gpu_c, 51)

  def test_missing_one_temp_does_not_hide_other(self):
    self.assertEqual(BatteryData(cpu_c=61).temperature_text(), 'CPU 61°C')
    self.assertEqual(BatteryData(percent=0).battery_text(), '0%')


  def test_layout_bounds(self):
    data = BatteryData(76, 4.0, 'Charging', 52, 49, 37)
    measure = lambda text, size: len(text) * size * 0.5
    wide = fit_layout(data, 1000, 80, measure)
    self.assertIsNotNone(wide)
    self.assertIn('BAT 37°C', ' '.join(wide.lines))
    narrow = fit_layout(data, 400, 80, measure)
    self.assertIsNotNone(narrow)
    self.assertLessEqual(narrow.width, 400)
    self.assertLessEqual(narrow.height, 80)
    self.assertIn('CPU', ' '.join(narrow.lines))
    self.assertIn('GPU', ' '.join(narrow.lines))
    self.assertIsNone(fit_layout(data, 100, 80, measure))
    self.assertIsNone(fit_layout(BatteryData(), 1000, 80, measure))


if __name__ == '__main__':
  unittest.main()
