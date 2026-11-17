#!/usr/bin/env bash
# rec1_selftest.sh — synthetic REC-1 flight (20 frames) -> rec1_to_fpvlog.py -> validate_fpvlog.py. PASS/FAIL.
set -euo pipefail
cd "$(dirname "$0")"
VALIDATOR=${VALIDATOR:-/home/ryan/.hermes/plans/fpv-vision/viz/validate_fpvlog.py}
WORK=$(mktemp -d "${TMPDIR:-/tmp}/rec1_selftest.XXXXXX")
trap 'rm -rf "$WORK"' EXIT
BASE=flight_20261116_153000
FD="$WORK/flights/frames/$BASE"           # the phone-side layout: flights/frames/<base>/
mkdir -p "$FD"
python3 - "$WORK/flights/$BASE.jsonl" "$FD" "$BASE" <<'PY'
import json, sys
out, fd, base = sys.argv[1], sys.argv[2], sys.argv[3]
lat0, lon0 = 47.4, 9.15
with open(out, "w") as f:
    for i in range(20):
        ms = 1794718332000 + i * 200
        lat, lon = lat0 + i * 2e-5, lon0 + i * 3e-5
        f.write(json.dumps({"k": "t", "t": ms - 15, "pitch": 2.0, "roll": -1.0, "yaw": 90.0 + i * 0.5,
                            "lat": lat, "lon": lon, "alt": 12.0 + i * 0.1, "vn": 1.0, "ve": 0.2,
                            "vd": -0.1, "batt": 90, "gimbal": -5.0, "flying": True, "sats": 14, "mode": "GPS"}) + "\n")
        f.write(json.dumps({"k": "f", "t": ms, "img": f"frames/{base}/frame_{ms}.jpg", "age": 15,
                            "lat": lat, "lon": lon, "alt": 12.0 + i * 0.1, "vn": 1.0, "ve": 0.2,
                            "vd": -0.1, "pitch": 2.0, "roll": -1.0, "yaw": 90.0 + i * 0.5, "gimbal": -5.0}) + "\n")
        with open(f"{fd}/frame_{ms}.jpg", "wb") as j:   # dummy bytes: the validator only checks existence
            j.write(b"\xff\xd8\xff\xe0REC1selftest\xff\xd9")
PY
python3 rec1_to_fpvlog.py "$WORK/flights/$BASE.jsonl"
if python3 "$VALIDATOR" "$WORK/flights/$BASE.fpvlog.jsonl"; then
    echo PASS
else
    echo FAIL
    exit 1
fi
