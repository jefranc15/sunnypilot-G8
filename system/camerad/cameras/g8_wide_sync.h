#pragma once

#include <cstdint>

// LG G8 ROAD+WIDE synchronization. Both SOFs come from the same camerad
// event loop. Never adjust a published timestamp or select a different model frame.
class G8WideSync {
public:
  enum class Stage { Baseline, Short, Restore, Tracking, Fallback };
  Stage stage = Stage::Baseline;
  int lines = 4024;
  int64_t phase_ns = 0;
  int64_t periods[3] = {};

  // Return zero for no register change. The high byte is always 0x0f.
  int update(int64_t road, int64_t wide) {
    if (stage == Stage::Fallback) return 0;
    if (road <= 0 || wide <= 0 || wide - road > 75000000 || road - wide > 75000000 ||
        (last_wide && (wide <= last_wide || wide - last_wide > 125000000)) || road < last_road) {
      if (!last_wide) return 0;
      return fallback();
    }
    last_wide = wide;
    last_road = road;

    // The most recent ROAD may be one frame earlier or later. Fold to
    // nearest SOF, keeping the previous direction near the half-period tie.
    constexpr int64_t period = 49985800;
    int64_t phase = (wide - road) % period;
    if (phase > period / 2) phase -= period;
    if (phase < -period / 2) phase += period;
    if (phase_ns > 23000000 && phase < -23000000) phase += period;
    else if (phase_ns < -23000000 && phase > 23000000) phase -= period;
    phase_ns = phase;

    if (stage != Stage::Tracking) {
      // A/B/A probe. Ignore eight frames after each change, measure 200
      // intervals, and reject gaps or an unconfirmed one-line response.
      if (++count == 8) start = wide;
      if (count < 208) return 0;
      count = 0;
      const int64_t interval = (wide - start) / 200;
      periods[static_cast<int>(stage)] = interval;
      if (interval < 49950000 || interval > 50020000) return fallback();
      if (stage == Stage::Baseline) {
        stage = Stage::Short;
        return request(4023);
      }
      if (stage == Stage::Short) {
        stage = Stage::Restore;
        return request(4024);
      }
      // Expected change is ~12,423 ns. Require both sides of the probe.
      for (int i = 0; i <= 2; i += 2) {
        const auto delta = periods[i] - periods[1];
        if (delta < 7000 || delta > 18000) return fallback();
      }
      stage = Stage::Tracking;
    }
    // Shorten WIDE when late, lengthen when early. Hysteresis prevents
    // toggling on timestamp jitter. No extra I2C packets are needed.
    if (phase_ns > 250000) return request(4023);
    if (phase_ns < -250000) return request(4024);
    return 0;
  }

private:
  int count = 0;
  int64_t start = 0, last_wide = 0, last_road = 0;

  int request(int value) {
    if (lines == value) return 0;
    lines = value;
    return lines;
  }

  int fallback() {
    stage = Stage::Fallback;
    return request(4024);
  }
};
