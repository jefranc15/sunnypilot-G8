#!/usr/bin/env python3
"""Convert a G8 ROAD-camera NV12 calibration capture to a lossless PNG."""

from __future__ import annotations

import argparse
import binascii
import re
import struct
import zlib
from pathlib import Path

import numpy as np


LAYOUT_RE = re.compile(
  r"visible=(?P<width>\d+)x(?P<height>\d+) "
  r"stride=(?P<stride>\d+) y_height=(?P<y_height>\d+) "
  r"uv_height=(?P<uv_height>\d+) uv_offset=(?P<uv_offset>\d+) "
  r"yuv_size=(?P<yuv_size>\d+)"
)


def parse_layout(line: str) -> dict[str, int]:
  match = LAYOUT_RE.search(line)
  if match is None:
    raise ValueError("layout does not contain a G8_COLOR_CAL_LAYOUT record")
  return {key: int(value) for key, value in match.groupdict().items()}


def nv12_to_rgb(data: bytes, layout: dict[str, int]) -> np.ndarray:
  width = layout["width"]
  height = layout["height"]
  stride = layout["stride"]
  y_height = layout["y_height"]
  uv_height = layout["uv_height"]
  uv_offset = layout["uv_offset"]
  expected = layout["yuv_size"]

  if width <= 0 or height <= 0 or width % 2 or height % 2:
    raise ValueError("visible width and height must be positive even numbers")
  if width > stride or height > y_height or height // 2 > uv_height:
    raise ValueError("visible dimensions exceed the captured NV12 planes")
  y_end = stride * y_height
  uv_end = uv_offset + stride * uv_height
  # VENUS allocations include extra data and aligned trailing storage after UV.
  # Keep validating the actual allocation size, but decode only the planes.
  if uv_offset < y_end or uv_end > expected:
    raise ValueError("reported NV12 planes overlap or exceed the allocation")
  if len(data) != expected:
    raise ValueError(f"capture size is {len(data)} bytes; expected {expected}")

  raw = np.frombuffer(data, dtype=np.uint8)
  y = raw[:y_end].reshape(y_height, stride)[:height, :width].astype(np.int32)
  uv = raw[uv_offset:uv_end].reshape(uv_height, stride)[:height // 2, :width]
  u = np.repeat(np.repeat(uv[:, 0::2], 2, axis=0), 2, axis=1).astype(np.int32) - 128
  v = np.repeat(np.repeat(uv[:, 1::2], 2, axis=0), 2, axis=1).astype(np.int32) - 128

  # BT.601 limited-range YUV, matching the camera's NV12 display conversion.
  c = np.maximum(y - 16, 0)
  r = (298 * c + 409 * v + 128) >> 8
  g = (298 * c - 100 * u - 208 * v + 128) >> 8
  b = (298 * c + 516 * u + 128) >> 8
  return np.clip(np.stack((r, g, b), axis=2), 0, 255).astype(np.uint8)


def png_chunk(kind: bytes, payload: bytes) -> bytes:
  crc = binascii.crc32(kind)
  crc = binascii.crc32(payload, crc) & 0xFFFFFFFF
  return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", crc)


def write_png(path: Path, rgb: np.ndarray) -> None:
  height, width, channels = rgb.shape
  if channels != 3:
    raise ValueError("RGB array must have exactly three channels")
  scanlines = b"".join(b"\x00" + rgb[row].tobytes() for row in range(height))
  png = (
    b"\x89PNG\r\n\x1a\n"
    + png_chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
    + png_chunk(b"IDAT", zlib.compress(scanlines, level=6))
    + png_chunk(b"IEND", b"")
  )
  path.write_bytes(png)


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--input", required=True, type=Path)
  parser.add_argument("--output", required=True, type=Path)
  parser.add_argument("--layout", required=True, help="G8_COLOR_CAL_LAYOUT journal line")
  args = parser.parse_args()

  layout = parse_layout(args.layout)
  rgb = nv12_to_rgb(args.input.read_bytes(), layout)
  write_png(args.output, rgb)
  print(f"Wrote {args.output} ({layout['width']}x{layout['height']})")


if __name__ == "__main__":
  main()
