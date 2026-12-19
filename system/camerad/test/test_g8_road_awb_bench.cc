#include <cassert>
#include <cmath>
#include <iostream>
#include "system/camerad/cameras/g8_road_awb_bench.h"

using namespace g8_awb_bench;

static Result step(Controller &c, uint32_t b, uint32_t r, int u, int v, unsigned n = 6500) {
  return c.update(b, r, u, v, u * 256, v * 256, n);
}

int main() {
  Controller c;
  // Persistent error is required; warm illumination asks for opposite red correction.
  auto a = step(c, 0xD9, 0xBC, 106, 138);
  assert(a.blue == 0xD9 && a.red == 0xBC);
  a = step(c, a.blue, a.red, 106, 138);
  assert(a.blue == 0xD9 && a.red == 0xBC);
  a = step(c, a.blue, a.red, 106, 138);
  assert(a.blue == 0xDD && a.red == 0xB8);

  // Neutral must hold the current gain, not drift to factory gain.
  c.reset();
  for (int i = 0; i < 50; ++i) {
    a = step(c, 0xE5, 0xD4, 128, 127);
    assert(a.blue == 0xE5 && a.red == 0xD4);
  }
  // Low evidence resets persistence, and smoothed/raw disagreement holds.
  c.reset();
  for (int i = 0; i < 2; ++i) step(c, 0xD9, 0xBC, 119, 122);
  a = step(c, 0xD9, 0xBC, 119, 122, 799);
  assert(a.blue == 0xD9 && a.red == 0xBC);
  a = step(c, 0xD9, 0xBC, 119, 122);
  assert(a.blue == 0xD9 && a.red == 0xBC);
  for (int i = 0; i < 6; ++i) {
    a = c.update(0xD9, 0xBC, 135, 135, 119 * 256, 122 * 256, 6500);
    assert(a.blue == 0xD9 && a.red == 0xBC);
  }
  // Limit detection and recovery in the opposite direction.
  c.reset();
  a = step(c, kBlueMax, kRedMin, 109, 138);
  assert(a.blue == kBlueMax && a.red == kRedMin && a.blue_limited && a.red_limited);
  for (int i = 0; i < 3; ++i) a = step(c, a.blue, a.red, 135, 120);
  assert(a.blue < kBlueMax && a.red > kRedMin);
  // Invalid values fail to hold.
  a = step(c, 0xD9, 0xBC, -1, 128);
  assert(a.blue == 0xD9 && a.red == 0xBC);

  // Illustrative linear response using local slopes measured in the daylight
  // sweep. This is NOT a physical simulation or validation of image quality.
  c.reset();
  a = {0xCE, 0xB4, false, false};
  for (int i = 0; i < 120; ++i) {
    int u = std::lround(119 + 0.14 * (int(a.blue) - 0xD9));
    int v = std::lround(122 + 0.25 * (int(a.red) - 0xBC));
    a = step(c, a.blue, a.red, u, v);
  }
  assert(a.blue > 0xF0 && a.blue < kBlueMax && !a.blue_limited);
  assert(a.red > 0xBC && a.red <= kRedMax);

  // Step to warm illumination: red must decrease, blue cannot exceed the
  // verified upper bound even if a residual cast remains.
  const auto daylight_red = a.red;
  for (int i = 0; i < 120; ++i) {
    int u = std::lround(106 + 0.15 * (int(a.blue) - 0xD9));
    int v = std::lround(130 + 0.23 * (int(a.red) - 0xB1));
    a = step(c, a.blue, a.red, u, v);
  }
  assert(a.blue == kBlueMax && a.blue_limited);
  assert(a.red < daylight_red && a.red >= kRedMin);
  // Return to daylight: blue must unwind rather than stay at the warm limit.
  const auto warm_blue = a.blue;
  const auto warm_red = a.red;
  for (int i = 0; i < 180; ++i) {
    int u = std::lround(119 + 0.14 * (int(a.blue) - 0xD9));
    int v = std::lround(122 + 0.25 * (int(a.red) - 0xBC));
    a = step(c, a.blue, a.red, u, v);
  }
  assert(a.blue < warm_blue && !a.blue_limited && a.red > warm_red);
  std::cout << "AWB bench controller synthetic tests passed\n";
}
