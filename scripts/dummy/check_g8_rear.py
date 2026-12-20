"""Read-only G8 preview check. Run after warmup, without a carState subscription."""
import time
from collections import Counter

from cereal import messaging
from msgq.visionipc import VisionIpcClient, VisionStreamType


def main():
  streams = VisionIpcClient.available_streams("camerad", block=False)
  road = VisionStreamType.VISION_STREAM_ROAD in streams
  wide = VisionStreamType.VISION_STREAM_WIDE_ROAD in streams
  driver = VisionStreamType.VISION_STREAM_DRIVER in streams
  print(f"VisionIPC ROAD={road} WIDE={wide} DRIVER={driver}")

  for name in ("ROAD", "WIDE_ROAD"):
    client = VisionIpcClient("camerad", getattr(VisionStreamType, "VISION_STREAM_" + name), True)
    if not client.connect(False):
      raise SystemExit(f"Missing {name} client")
    print(f"{name}: {client.width}x{client.height}, {client.buffer_len} bytes")
    if (client.width, client.height) != (2016, 1136):
      raise SystemExit(f"Unexpected {name} dimensions")
  # A sixteenth carState reader can evict all existing readers on this G8.
  services = ["roadCameraState", "wideRoadCameraState", "modelV2", "selfdriveState",
              "radarState", "longitudinalPlan"]
  sm = messaging.SubMaster(services)
  counts, valid, contexts = Counter(), Counter(), 0
  start = time.monotonic()
  while time.monotonic() - start < 15:
    sm.update(100)
    for name in services:
      if sm.updated[name]:
        counts[name] += 1
        valid[name] += int(sm.valid[name])
    if sm.updated["longitudinalPlan"] and sm["longitudinalPlan"].dngaContext.radarMonoTime:
      contexts += 1

  elapsed = time.monotonic() - start
  for name in services:
    print(f"{name:22} {counts[name]/elapsed:5.1f} Hz  valid={valid[name]}/{counts[name]}  freq_ok={sm.freq_ok[name]}")
  print(f"DNGA contexts {contexts}/{counts['longitudinalPlan']}")
  state = sm["selfdriveState"]
  print("Experimental mode", state.experimentalMode, "Alert", state.alertType, state.alertText1, state.alertText2)
  if not (road and wide and not driver and sm.all_checks() and all(valid[n] == counts[n] > 0 for n in services)):
    raise SystemExit("Preview or message health check failed. Inspect the rates and alerts above.")


if __name__ == "__main__":
  main()
