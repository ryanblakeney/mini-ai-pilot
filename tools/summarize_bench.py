#!/usr/bin/env python3
"""
Deterministic bench/flight log summarizer for Rook & Drone Relay.

Prevents log-reading errors by extracting exact structured facts from:
  - ~/dji-relay-logs/app.log (boot models, engaged vs disengaged depth perf, v2 pipeline lines, kills)
  - ~/dji-relay-logs/flights/flight_*.jsonl (commands by mode, POLICY vx<0, kill events, telemetry gaps)

Usage:
  python3 tools/summarize_bench.py --flight ~/dji-relay-logs/flights/flight_20261201_132032.jsonl \
                                   --app-log ~/dji-relay-logs/app.log
"""
import argparse
import json
import re
from collections import Counter
from pathlib import Path

PERF_RE = re.compile(
    r"\[perf\] vision ([\d.]+) fps \| detect (\d+) ms \| re-id (\S+(?: ms)?) \| depth (off|\d+ ms)"
)
V2_RE = re.compile(
    r"\[pilot\] v2 pipeline: occ pts (\d+), infer (-?\d+) ms, occ (\d+) ms, state (\w+), tss ([\d.]+)"
)
KILL_RE = re.compile(r"\[pilot\] STOP: (kill-switch: .*?|STOP pressed|remote stick moved) ->")
MODEL_RE = re.compile(r"\[(policy|vision)\] (.*(?:loaded|policy\.onnx|unavailable|FAILED).*)")


def summarize_flight(path: Path) -> dict:
    by_mode = Counter()
    neg_sf_by_mode = Counter()
    stops = []
    telem_count = 0
    max_gap_ms = 0
    prev_t = None
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            k = r.get("k")
            if k == "c":
                m = r.get("mode", "?")
                by_mode[m] += 1
                sf = r.get("sf")
                if isinstance(sf, (int, float)) and sf < -0.001:
                    neg_sf_by_mode[m] += 1
            elif k == "e" and r.get("e") == "stop":
                stops.append({"t": r.get("t"), "reason": r.get("i")})
            elif k == "t":
                telem_count += 1
                t = r.get("t")
                if isinstance(t, (int, float)):
                    if prev_t is not None and t - prev_t > max_gap_ms:
                        max_gap_ms = int(t - prev_t)
                    prev_t = t
    return {
        "flight": str(path),
        "telemetry_samples": telem_count,
        "raw_max_telem_gap_ms": max_gap_ms,
        "commands_by_mode": dict(by_mode),
        "negative_sf_by_mode": dict(neg_sf_by_mode),
        "stop_events": stops,
    }


def summarize_app_log(path: Path, tail_lines: int = 2000) -> dict:
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()[-tail_lines:]
    boot_models = []
    v2_lines = []
    depth_on_ms = []
    depth_off_count = 0
    kills = []
    for ln in lines:
        if m := MODEL_RE.search(ln):
            boot_models.append(m.group(0))
        if m := V2_RE.search(ln):
            v2_lines.append({
                "occ_pts": int(m.group(1)),
                "infer_ms": int(m.group(2)),
                "occ_ms": int(m.group(3)),
                "state": m.group(4),
                "tss": float(m.group(5)),
            })
        if m := PERF_RE.search(ln):
            d = m.group(4)
            if d == "off":
                depth_off_count += 1
            else:
                depth_on_ms.append(int(d.split()[0]))
        if m := KILL_RE.search(ln):
            kills.append(m.group(1))
    return {
        "app_log_tail_lines": len(lines),
        "boot_model_lines": boot_models[-8:],
        "v2_pipeline_line_count": len(v2_lines),
        "v2_states_seen": sorted({v["state"] for v in v2_lines}),
        "depth_on_samples": len(depth_on_ms),
        "depth_on_ms_range": [min(depth_on_ms), max(depth_on_ms)] if depth_on_ms else None,
        "depth_off_samples": depth_off_count,
        "stop_reasons_seen": Counter(kills),
    }


def main():
    ap = argparse.ArgumentParser(description="Deterministic Drone Relay bench-log summarizer")
    ap.add_argument("--flight", type=Path, required=True)
    ap.add_argument("--app-log", type=Path, default=Path.home() / "dji-relay-logs" / "app.log")
    ap.add_argument("--tail", type=int, default=2000)
    args = ap.parse_args()
    out = {
        "flight_summary": summarize_flight(args.flight),
        "app_log_summary": summarize_app_log(args.app_log, args.tail) if args.app_log.exists() else None,
    }
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
