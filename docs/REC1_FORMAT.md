# REC-1 — camera frames + synced pose in the flight recorder (v0.13.16)

**STATUS: FROZEN contract** — this is the format PARALLAX-2 codes against. Recorder-side core:
`FrameRecorder.kt` (gate/lines/cap/summary) + `Recorder.kt` (wiring). Feature default OFF; armed
via Settings > Display > "Rec frames" (prefs key `recframes`); the Record button shows `(+f)` while armed.

## The k:'f' line (one per SAVED frame, appended to the same flight jsonl)

```json
{"k":"f","t":<frameMs>,"img":"frames/<flightBase>/frame_<frameMs>.jpg","age":<ageMs>,
 "lat":..,"lon":..,"alt":..,"vn":..,"ve":..,"vd":..,"pitch":..,"roll":..,"yaw":..,"gimbal":..}
```

- `t` = **frameMs**: phone epoch ms, stamped at YUV/BMP *arrival* (the SDK callback carries no timestamp).
- `img` = path relative to the flight jsonl. Frames live at `<external files>/flights/frames/<flightBase>/frame_<frameMs>.jpg`,
  960x540 JPEG q80. `flightBase` = flight jsonl name without `.jsonl` (e.g. `flight_20261116_153000`).
- `age` = frameMs − t.tMs of the **latest telemetry sample** (updated on EVERY `Recorder.telemetry` call,
  even sub-90 ms ones the ~10 Hz `k:"t"` writer skips). `-1` if no telemetry arrived yet; pose fields are JSON `null` then.
- `alt` = altM, `gimbal` = gimbalPitch; pitch/roll/yaw degrees (DJI signs: pitch nose-up +, roll right-wing +, yaw N-of-E clockwise).
- Events: `e:"frames" i:"on"` at start; at stop `e:"frames-summary" i:"saved N dropped M cap C age med <ms> age max <ms> jpg ms avg <X>"`
  (`(cap 3600)` replaces `cap C` when the cap was hit; `age med none` when no telemetry ever arrived).
  Median = sorted, lower-middle. Drops are counted, never silent (cap 3600/flight + full encode queue).
- Capture cadence: 5 Hz gate (200 ms) applied in the video callback **before** the preview thermal skip,
  so recording keeps 5 Hz even when the preview throttles. Feature off = one volatile boolean read.

## Upload (after the jsonl, same thread)

jsonl first (unchanged), then each frame ascending: `POST http://100.115.127.16:8233/file?name=frame_<ms>.jpg&flight=<flightBase>`.
Stops after 3 consecutive failures; logs `frames uploaded N/M`. `tools/logsink.py` honours the `flight`
query param (both params `os.path.basename`-sanitized) and stores `~/dji-relay-logs/flights/<flight>/<name>`;
without it, behaves exactly as before (flat file). Against an OLD sink a frame POST degrades to a flat file — accepted.

## Recorder-native vs fpvlog boundary

The k:'f' line is **recorder-native**, NOT fpvlog. The frozen fpvlog/1 (`viz/SPEC_fpvlog.md`) is produced
lab-side from a downloaded bench flight:

```bash
# on sable, after a bench flight: ~/dji-relay-logs/flights/flight_<...>.jsonl (+ flight frames dir)
python3 tools/rec1_to_fpvlog.py flight_<...>.jsonl [frames_dir]   # -> flight_<...>.fpvlog.jsonl (+ frames/ copies)
python3 /home/ryan/.hermes/plans/fpv-vision/viz/validate_fpvlog.py flight_<...>.fpvlog.jsonl
bash tools/rec1_selftest.sh                                        # synthetic end-to-end check
```

Converter assumptions (see its docstring): equirectangular local metres around the first valid fix
(x=(lat−lat0)·111320, y=(lon−lon0)·111320·cos lat0, z=−alt), quaternion `qYaw(z)·qPitch(y)·qRoll(x)`
from DJI degrees (NED), PLACEHOLDER intrinsics fx=fy=641 @ 960x540, frames without a valid fix skipped + counted.
