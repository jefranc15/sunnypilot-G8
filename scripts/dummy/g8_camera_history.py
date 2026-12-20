"""Inspect saved camera evidence without opening any live messaging sockets."""
import argparse
import bz2
import os
from collections import Counter
from pathlib import Path

from cereal import log


def inspect(path):
  data = path.read_bytes()
  if path.suffix == ".zst":
    import zstandard
    with zstandard.ZstdDecompressor().stream_reader(data) as stream:
      data = stream.read()
  elif path.suffix == ".bz2":
    data = bz2.decompress(data)
  counts = Counter()
  commit = "unknown"
  for event in log.Event.read_multiple_bytes(data):
    kind = event.which()
    if kind == "initData":
      commit = event.initData.gitCommit[:10] or "unknown"
    if kind in ("roadCameraState", "wideRoadCameraState", "driverCameraState") and event.valid:
      counts[kind] += 1
  return commit, [counts[k] for k in ("roadCameraState", "wideRoadCameraState", "driverCameraState")]


def samples(root):
  # Prefer qlogs to bound memory. Sample the earliest available segment per route.
  selected = {}
  for folder in root.iterdir():
    route, sep, segment = folder.name.rpartition("--")
    if not sep or not segment.isdigit() or not folder.is_dir():
      continue
    for name in ("qlog.zst", "qlog.bz2", "qlog", "rlog.zst", "rlog.bz2", "rlog"):
      file = folder / name
      if file.is_file() and file.stat().st_size:
        if route not in selected or int(segment) < selected[route][0]:
          selected[route] = (int(segment), file)
        break
  return sorted((x[1] for x in selected.values()), key=lambda f: f.stat().st_mtime, reverse=True)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--root", type=Path, default=Path(os.getenv("LOG_ROOT", "/data/media/0/realdata")))
  parser.add_argument("--limit", type=int, default=16)
  args = parser.parse_args()
  paths = samples(args.root)[:args.limit]
  if not paths:
    raise SystemExit("No local segments found. Try --root /mnt/external_realdata")
  print("Valid camera messages per sampled segment (qlogs are decimated, not frame rates)")
  for path in paths:
    try:
      commit, (road, wide, driver) = inspect(path)
      print(f"{path.parent.name} {path.name} {commit} road={road} wide={wide} driver={driver}", flush=True)
    except Exception as exc:
      print(f"{path.parent.name}: unreadable ({type(exc).__name__})")


if __name__ == "__main__":
  main()
