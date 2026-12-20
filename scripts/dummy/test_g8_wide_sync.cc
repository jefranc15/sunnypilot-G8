// g++ -std=c++17 -I. scripts/dummy/test_g8_wide_sync.cc -o /tmp/g8sync && /tmp/g8sync
#include <cassert>
#include <cmath>
#include <cstdio>
#include "system/camerad/cameras/g8_wide_sync.h"

using Stage = G8WideSync::Stage;
constexpr int64_t road_period = 49985800;
constexpr int64_t baseline = 49989510;
constexpr int64_t shortened = baseline - 12423;
constexpr int64_t origin = 200 * road_period;

int main() {
  int worst = 0;
  for (int offset = -25; offset <= 25; ++offset) {
    G8WideSync sync;
    int64_t wide = origin + offset * 1000000;
    int applied = 4024;
    int settled = 0;
    for (int i = 0; i < 12000; ++i) {
      // Last ROAD at WIDE handling time, with varying processing delay.
      const int64_t road = (wide + (i % 7) * 1000000) / road_period * road_period;
      const int next = sync.update(road, wide + (i % 3 - 1) * 10000);
      assert(next == 0 || next == 4023 || next == 4024);
      wide += applied == 4024 ? baseline : shortened;
      if (next) applied = next;
      if (i >= 623) assert(sync.stage == Stage::Tracking);
      if (std::abs(sync.phase_ns) > 400000) settled = i + 1;
    }
    if (settled > worst) worst = settled;
    assert(settled < 8000);
  }
  printf("51 simulated starts, worst settling time %.2f seconds at 20 Hz\n", worst / 20.);
  G8WideSync ignored;
  for (int i = 0; i < 700; ++i) {
    ignored.update(origin + i * road_period, origin + i * baseline);
  }
  assert(ignored.stage == Stage::Fallback && ignored.lines == 4024);
  G8WideSync stale;
  for (int i = 0; i < 210; ++i) stale.update(origin + i * road_period, origin + i * baseline);
  assert(stale.lines == 4023);
  assert(stale.update(0, origin + 210 * baseline) == 4024);
  assert(stale.stage == Stage::Fallback);
  G8WideSync gap;
  for (int i = 0; i < 210; ++i) {
    if (i != 100) gap.update(origin + i * road_period, origin + i * baseline);
  }
  assert(gap.stage == Stage::Fallback && gap.lines == 4024);
}
