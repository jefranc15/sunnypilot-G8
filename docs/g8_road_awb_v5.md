# IMX363 adaptive white balance V5

V5 is enabled by default on the LG G8 IMX363 ROAD stream through `launch_g8.sh`.
Driver and wide streams retain their existing V4 behavior. There are no changes
to AE, CCM, camera geometry, or vehicle control. Assess initial captures while
parked before using the image path for driving or model evaluation.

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

## V5 behavior and limits

Update relative to actual applied gains. Raw and EMA chroma must agree outside a
two-count deadband for three observations; no correction with fewer than 800
near-neutral samples. Rate is at most four register counts per three 1 Hz
observations. At neutral, hold the actual gain. Bounds are deliberately limited
to the existing low bounds and the highest stationary tested manual gains:
B B8–150, R B0–D4 (hex). A remaining blue error at 150 is possible in warm light: log
saturation and do not silently widen the range. Color-rich scenes can still bias
the near-neutral heuristic, so optical and model-input validation across varied
lighting remains required.

The source is compiled with `G8_ENABLE_AWB_V5`. Runtime activation requires
`G8_DYNAMIC_AWB_ROAD=1` and `G8_ROAD_AWB_V5=1`, both set by the G8 launcher.
Dynamic ROAD CCM and manual white-balance overrides must remain unset. Logs carry
`G8_ROAD_AWB_V5` and report each axis limit.

## Offline test

From the source root:

    c++ -std=c++17 -Wall -Wextra -Werror -I. system/camerad/test/test_g8_road_awb_v5.cc -o /tmp/g8_awb_v5_test
    /tmp/g8_awb_v5_test

This checks bounded updates, persistence, holds, limit detection, reversal,
and illustrative synthetic daylight→warm→daylight transitions. Native camerad compilation
and hardware/optical tests are still required. A full road-safety validation
would require further diverse illumination, real scene and model replay
regression evidence, not just a neutral chart.

Capture a parked daylight reference first. Trigger `/data/G8_CAPTURE_COLOR_FRAME`;
the next ROAD frame is written to `/data/g8-color-calibration.nv12` for conversion
and visual review.

