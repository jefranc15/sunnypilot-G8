#pragma once

#include <algorithm>
#include <cstdint>

// Experimental IMX363 controller for isolated camera benches.
// The limits are deliberately conservative until the gain response is measured
// over more illuminants. In particular, hitting a limit is not convergence.
namespace g8_awb_bench {

constexpr int kBlueMin = 0xB8;
constexpr int kBlueMax = 0x150;  // highest bench-observed manual blue gain; not road-qualified
constexpr int kRedMin = 0xB0;
constexpr int kRedMax = 0xD4;   // highest verified manual red gain
constexpr int kNeutralTarget = 128;
constexpr int kDeadband = 2;
constexpr unsigned kMinNeutralSamples = 800;

struct Result {
  uint32_t blue;
  uint32_t red;
  bool blue_limited;
  bool red_limited;
};

class Controller {
public:
  void reset() {
    blue_state_ = {};
    red_state_ = {};
  }

  Result update(uint32_t blue, uint32_t red, int med_u, int med_v,
                int ema_u_q8, int ema_v_q8, unsigned neutral_samples) {
    // Fail to hold, not to a different gain, on invalid evidence.
    if (neutral_samples < kMinNeutralSamples || med_u < 0 || med_u > 255 ||
        med_v < 0 || med_v > 255 || ema_u_q8 < 0 || ema_u_q8 > 255 * 256 ||
        ema_v_q8 < 0 || ema_v_q8 > 255 * 256 ||
        blue < kBlueMin || blue > kBlueMax || red < kRedMin || red > kRedMax) {
      reset();
      return {blue, red, false, false};
    }
    const int raw_u_error = kNeutralTarget - med_u;
    const int raw_v_error = kNeutralTarget - med_v;
    const int blue_dir = agree(raw_u_error, kNeutralTarget * 256 - ema_u_q8);
    const int red_dir = agree(raw_v_error, kNeutralTarget * 256 - ema_v_q8);
    const bool blue_limited = (blue_dir > 0 && blue == kBlueMax) ||
                              (blue_dir < 0 && blue == kBlueMin);
    const bool red_limited = (red_dir > 0 && red == kRedMax) ||
                             (red_dir < 0 && red == kRedMin);
    const int next_b = advance(blue, blue_limited ? 0 : blue_dir, raw_u_error,
                               kBlueMin, kBlueMax, blue_state_);
    const int next_r = advance(red, red_limited ? 0 : red_dir, raw_v_error,
                               kRedMin, kRedMax, red_state_);
    return {static_cast<uint32_t>(next_b), static_cast<uint32_t>(next_r),
            blue_limited, red_limited};
  }

private:
  struct Axis {
    int direction = 0;
    unsigned count = 0;
  };
  Axis blue_state_;
  Axis red_state_;

  // Raw median and smoothed median must agree outside a two-count deadband.
  // This avoids moving in the previous illuminant's direction during transitions.
  static int agree(int raw_error, int smoothed_error_q8) {
    if (raw_error > kDeadband && smoothed_error_q8 > kDeadband * 256) return 1;
    if (raw_error < -kDeadband && smoothed_error_q8 < -kDeadband * 256) return -1;
    return 0;
  }

  static int advance(int current, int direction, int error, int lo, int hi, Axis &axis) {
    if (!direction) {
      axis = {};
      return current;
    }
    if (axis.direction != direction) axis = {direction, 0};
    if (++axis.count < 3) return current;
    axis.count = 0;
    // Change relative to the ACTUAL gain, never to the factory baseline.
    // At most four register counts per three 1 Hz observations.
    const int magnitude = std::clamp((error < 0 ? -error : error) / 2, 1, 4);
    return std::clamp(current + direction * magnitude, lo, hi);
  }
};

}  // namespace g8_awb_bench
