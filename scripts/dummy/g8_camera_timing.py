"""Read-only R9.1 camera timing diagnostic. Positive skew means WIDE starts later."""
import argparse
import time
from pathlib import Path

import numpy as np


def period_ms(frames):
  # Use frame IDs so a missed publication doesn't count as a longer frame.
  ids, times = np.asarray(list(frames.items()), dtype=np.int64).T
  if len(ids) < 2 or np.any(np.diff(ids) <= 0) or np.any(np.diff(times) <= 0):
    raise ValueError("Too few frames or camera restarted. Repeat the capture.")
  return float(np.polyfit(ids - ids[0], (times - times[0]) / 1e6, 1)[0])


def analyze(road, wide, pairs):
  rp, wp = period_ms(road), period_ms(wide)
  matched = [(road[r], wide[w]) for r, w in pairs if r in road and w in wide]
  if not matched:
    raise ValueError("No valid model pairs matched both camera streams")
  main, extra = np.asarray(matched, dtype=np.int64).T
  signed = (extra - main) / 1e6
  available = np.array(sorted(wide.values()), dtype=np.int64)
  idx = np.searchsorted(available, main)
  nearest = np.minimum(abs(available[np.maximum(0, idx - 1)] - main),
                       abs(available[np.minimum(len(available) - 1, idx)] - main)) / 1e6
  return rp, wp, signed, nearest


def main():
  from cereal import messaging

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--seconds", type=int, default=60, choices=range(5, 601), metavar="5-600")
  args = parser.parse_args()
  road, wide, pairs = {}, {}, []
  cameras = {"roadCameraState": road, "wideRoadCameraState": wide}
  sm = messaging.SubMaster([*cameras, "modelV2"])
  end = time.monotonic() + args.seconds
  print(f"Recording {args.seconds}s of camera timestamps and model frame IDs...", flush=True)
  while time.monotonic() < end:
    sm.update(100)
    for name, frames in cameras.items():
      if sm.updated[name] and sm.valid[name] and sm[name].timestampSof:
        frame = sm[name]
        if frame.frameId in frames and frames[frame.frameId] != frame.timestampSof:
          raise SystemExit("Camera frame ID reused. Repeat the capture.")
        frames[frame.frameId] = frame.timestampSof
    if sm.updated["modelV2"] and sm.valid["modelV2"]:
      m = sm["modelV2"]
      pairs.append((m.frameId, m.frameIdExtra))

  status = Path("/run/g8-dummy-onroad/wide-sync")
  if status.exists():
    print("Last sync report:", status.read_text().strip() or "unavailable",
          f"(age {time.time() - status.stat().st_mtime:.1f}s)")
  print(f"Valid frames ROAD={len(road)} WIDE={len(wide)} model={len(pairs)}")
  if min(len(road), len(wide)) < 2:
    raise SystemExit("Both cameras must be publishing valid timestamps")
  try:
    rp, wp, signed, nearest = analyze(road, wide, pairs)
  except ValueError as exc:
    raise SystemExit(str(exc)) from exc
  print(f"Matched {len(signed)}/{len(pairs)} model pairs")
  print(f"Period ms ROAD={rp:.5f} WIDE={wp:.5f}  estimated relative drift={(wp-rp)*60000/rp:+.2f} ms/min")
  print("WIDE minus ROAD median ms by quarter of matched frames (positive = WIDE later)")
  print(" ".join(f"{np.median(q):+.3f}" for q in np.array_split(signed, 4) if len(q)))
  print(f"Signed jumps over half a frame: {np.count_nonzero(abs(np.diff(signed)) > wp / 2)}")
  for label, values in (("Model", abs(signed)), ("Nearest recorded WIDE (offline)", nearest)):
    print(f"{label} absolute ms median={np.median(values):.3f} p95={np.percentile(values, 95):.3f} "
          f"max={max(values):.3f} above 10 ms={np.count_nonzero(values > 10)}/{len(values)}")

  if args.seconds >= 120:
    cutoff = max(road.values()) - 120_000_000_000
    tail = [(r, w) for r, w in pairs if road.get(r, -1) >= cutoff and w in wide]
    if tail:
      skew = np.abs([(wide[w] - road[r]) / 1e6 for r, w in tail])
      print(f"Final 120s matched pairs={len(tail)} median={np.median(skew):.3f} ms "
            f"p95={np.percentile(skew, 95):.3f} ms above 10 ms={np.count_nonzero(skew > 10)}")
    else:
      print("No matched frames in final 120s")


if __name__ == "__main__":
  main()
