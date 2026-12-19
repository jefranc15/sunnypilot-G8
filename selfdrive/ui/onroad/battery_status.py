"""G8-only, non-interactive battery and temperature display.

Adapted from avarakin/sunnypilot-G8-tracking, g8-local. Callers pass
only the free rectangle between existing UI elements; the widget never
covers speed, the experiment button or update/alert buttons.
"""
import pyray as rl

from openpilot.selfdrive.ui.onroad.g8_battery_data import BatteryDataReader, fit_layout, is_g8
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

BG = rl.Color(0, 0, 0, 153)
BORDER = rl.Color(255, 255, 255, 75)
DIM = rl.Color(200, 200, 200, 220)
GREEN = rl.Color(128, 216, 166, 255)
RED = rl.Color(224, 108, 117, 255)


class BatteryWidget:
  def __init__(self):
    self.enabled = is_g8()
    self.reader = BatteryDataReader() if self.enabled else None
    self.font = gui_app.font(FontWeight.SEMI_BOLD) if self.enabled else None

  def render(self, rect: rl.Rectangle):
    if not self.enabled or rect.width < 160 or rect.height < 44:
      return
    data = self.reader.read()
    layout = fit_layout(data, rect.width, rect.height,
                        lambda line, size: measure_text_cached(self.font, line, size).x)
    if layout is not None:
      self._draw(rect, layout.lines, layout.font_size, layout.width, layout.height, data, layout.icon_width)

  def _draw(self, rect, lines, font_size, w, h, data, icon_width):
    x = rect.x + (rect.width - w) / 2
    y = rect.y + (rect.height - h) / 2
    pill = rl.Rectangle(x, y, w, h)
    rl.draw_rectangle_rounded(pill, 0.22, 12, BG)
    rl.draw_rectangle_rounded_lines_ex(pill, 0.22, 12, 2, BORDER)
    if icon_width:
      gx, gy = x + 16, y + (h - 20) / 2
      color = GREEN if data.status in ('Charging', 'Full') else RED if data.percent <= 15 else rl.WHITE
      rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(gx, gy, 36, 20), 0.24, 6, 2, DIM)
      rl.draw_rectangle_rounded(rl.Rectangle(gx + 37, gy + 5, 4, 10), 0.5, 4, DIM)
      fill = 30 * data.percent / 100
      if fill > 0:
        rl.draw_rectangle_rounded(rl.Rectangle(gx + 3, gy + 3, fill, 14), 0.18, 4, color)
    top = y + (h - len(lines) * (font_size + 4)) / 2
    for i, line in enumerate(lines):
      rl.draw_text_ex(self.font, line, rl.Vector2(x + 16 + icon_width, top + i * (font_size + 4)),
                      font_size, 0, rl.WHITE)
