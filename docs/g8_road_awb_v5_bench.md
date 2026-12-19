# IMX363 adaptive white balance V5 — bench review only

This candidate is **not enabled in normal driving** and is not a safety validation.
Keep the car interface physically disconnected while evaluating it.
No changes to model, driver/wide camera, AE, CCM, calibration, or camera geometry.
Production V4 remains the default. On staging-tici the experiment is excluded
from normal builds by a dedicated compile-time guard. No production build or
startup configuration defines that guard.

## Evidence

| Illuminant and gain mode | U | V | B | R |
| --- | ---: | ---: | --- | --- |
| Daylight V4 | 118 | 122 | D9 | BC |
| Daylight fixed test | 122 | 127 | F0 | D4 |
| Warm white V4 | 106 | 130 | D9 | B1 |
| Warm white fixed daylight gains | 109 | 138 | F0 | D4 |
| Warm white manual sweep | 113 | 130 | 100 | B1 |
| Warm white manual sweep | 116 | 130 | 110 | B1 |
| Warm white manual sweep | 120 | 129 | 130 | B1 |
| Warm white manual sweep | 124 | 128 | 150 | B1 |

Target neutral chroma is 128/128. These are observed global near-neutral-pixel
medians for a stationary white-background scene, not independent color truth.
Warm white needs less red than daylight. Current V4 repeatedly anchors its
targets to original gains, so its target corrections saturate before neutral.
Fixed daylight gains are not appropriate across illuminants.

## Candidate behavior and limits

Update relative to actual applied gains. Raw and EMA chroma must agree outside a
two-count deadband for three observations; no correction with fewer than 800
near-neutral samples. Rate is at most four register counts per three 1 Hz
observations. At neutral, hold the actual gain. Bounds are deliberately limited
to the existing low bounds and the highest stationary tested manual gains:
B B8–150, R B0–D4 (hex). A remaining blue error at 150 is possible in warm light: log
saturation and do not silently widen the range. These values are not qualified
for use on the road. Color-rich scenes can still bias the near-neutral heuristic.

The new path requires a separately reviewed bench build as well as the explicit
runtime and camera isolation conditions. It is not available in a normal build. It uses the same
image sampling and exposure/CCM pipeline as V4. The flag is not in any startup
configuration or updater. Bench camera logs carry G8_ROAD_AWB_V5_BENCH and
report each axis limit. The flag itself does not detect a physical Panda; isolate
hardware and stop openpilot before any bench run.

## Offline test

From the source root:

    c++ -std=c++17 -Wall -Wextra -Werror -I. system/camerad/test/test_g8_road_awb_bench.cc -o /tmp/g8_awb_bench_test
    /tmp/g8_awb_bench_test

This checks bounded updates, persistence, holds, limit detection, reversal,
and illustrative synthetic daylight→warm→daylight transitions. Native camerad compilation
and hardware/optical tests are still required. A full road-safety validation
would require further diverse illumination, real scene and model replay
regression evidence, not just a neutral chart.

Do not replace or run the production camera binary with this candidate. A
separate bench build and the simulator/physical isolation plan must be reviewed
before hardware execution.
