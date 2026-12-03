#!/usr/bin/env python3
"""Strict validator for Drone Relay flight-recording JSONL files (one JSON object per line).

Read-only by design: it never writes anything, especially not into the corpus.

Schema (current master writers: app/src/main/java/com/ryan/dronerelay/Recorder.kt):
  k='t'    telemetry  t,pitch,roll,yaw,lat,lon,alt,vn,ve,vd,batt,gimbal,flying,sats,mode
  k='c'    command    t,mode,pf,pr,pd,py,sf,sr,sd,sy,why
  k='s'    sticks     t,lx,ly,rx,ry
  k='e'    event      t,e,i
  k='v3d'  voxel map  t,pos[3],yaw(str),pts[[n,e,u],...]
  k='sim'  FC-sim     t,kind,latencyMs,detail
Legacy kinds accepted with WARN: f, sp, st, ps, g, pr.  Unknown kinds: WARN.

Checks:
  FAIL: non-strict JSON (NaN/Infinity constants — a production defect: the old writer
        interpolated raw NaN); missing/ill-typed/out-of-range required fields; per-kind
        timestamp stream going backwards; stray timestamps outside the session window
        (min-60s..max+60s vs the dominant stream); a corrupt line NOT at EOF.
  WARN: NaN lines with --allow-nan (legacy corpus); truncated last line at EOF
        ('salvage: N-1 valid lines recovered, last line truncated' — expected kill evidence);
        null lat/lon in k='t' (GPS unfixed); no rec_stop end marker; rate sanity
        (k='t' median dt outside 90-3000 ms with >=20 lines; k='v3d' median dt outside
        800-2500 ms with >=10 lines); legacy/unknown kinds; k='f' frames dir absent;
        empty file.
Exit status is non-zero iff at least one file FAILs. With --allow-nan a file flagged only
by NaN lines counts as PASS(warn) instead of FAIL.

Usage:
  tools/validate_flight.py [--quiet] [--allow-nan] FILE [FILE...]
  tools/validate_flight.py DIR          # every *.jsonl inside (not recursive)
"""
import argparse
import glob
import json
import os
import statistics
import sys

CURRENT_KINDS = {"t", "c", "s", "e", "v3d", "sim"}
LEGACY_KINDS = {"f", "sp", "st", "ps", "g", "pr"}

REQUIRED = {
    "t": ["t", "pitch", "roll", "yaw", "lat", "lon", "alt", "vn", "ve", "vd",
          "batt", "gimbal", "flying", "sats", "mode"],
    "c": ["t", "mode", "pf", "pr", "pd", "py", "sf", "sr", "sd", "sy", "why"],
    "s": ["t", "lx", "ly", "rx", "ry"],
    "e": ["t", "e", "i"],
    "v3d": ["t", "pos", "yaw", "pts"],
    "sim": ["t", "kind", "latencyMs", "detail"],
}
NUM_NULLABLE = {
    "t": ["pitch", "roll", "yaw", "lat", "lon", "alt", "vn", "ve", "vd", "gimbal"],
    "c": ["pf", "pr", "pd", "py", "sf", "sr", "sd", "sy"],
    "s": ["lx", "ly", "rx", "ry"],
}
STR_REQ = {
    "t": ["mode"], "c": ["mode", "why"], "sim": ["kind", "detail"], "e": ["e", "i"],
}

WINDOW_MS = 60_000          # stray-clock tolerance across streams
RATE_T = (90, 3000)         # ms median dt window for k='t' (>=20 lines)
RATE_V3D = (800, 2500)      # ms median dt window for k='v3d' (>=10 lines)


from typing import Any, TypeGuard


def is_num(v: Any) -> TypeGuard[float]:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


class NanConstant(ValueError):
    pass


def _reject_const(c):
    raise NanConstant("non-finite JSON constant: " + c)


def _scan_nonfinite(obj):
    """Return a sample name of the first non-finite float in a parsed object (1 level deep)."""
    def hit(v):
        return isinstance(v, float) and not (-float("inf") < v < float("inf"))
    if isinstance(obj, dict):
        for k, v in obj.items():
            if hit(v):
                return str(k)
            if isinstance(v, list) and any(hit(x) for x in v):
                return str(k)
    return None


class Report:
    def __init__(self):
        self.errors = []
        self.warnings = []
        self.info = []

    def fail(self, msg): self.errors.append(msg)
    def warn(self, msg): self.warnings.append(msg)
    def note(self, msg): self.info.append(msg)

    @property
    def status(self):
        if self.errors:
            return "FAIL"
        if self.warnings:
            return "PASS(warn)"
        return "PASS"


def _check_line(obj, kind, lineno, rep, lines_by_kind, nan_count, img_refs):
    if not isinstance(obj, dict):
        rep.fail(f"line {lineno}: not a JSON object")
        return None
    k = obj.get("k")
    if k == "f" and isinstance(obj.get("img"), str):
        img_refs.append(obj["img"])
    # non-finite float check (only reachable with --allow-nan parse mode)
    if nan_count is not None:
        bad = _scan_nonfinite(obj)
        if bad is not None:
            nan_count[0] += 1
            rep.warn(f"line {lineno}: non-finite value in {bad!r} (NaN/Infinity)")
    # t must be a positive epoch-ms int
    tv = obj.get("t")
    if not is_num(tv) or tv <= 0 or (isinstance(tv, float) and not (-float("inf") < tv < float("inf"))):
        rep.fail(f"line {lineno}: field 't' must be a positive epoch-ms number, got {tv!r}")
        return None
    if k in REQUIRED:
        for f in REQUIRED[k]:
            if f not in obj:
                rep.fail(f"line {lineno}: k={k!r} missing required field {f!r}")
        for f in NUM_NULLABLE.get(k, []):
            v = obj.get(f, 0)
            if not (v is None or is_num(v)):
                rep.fail(f"line {lineno}: field {f!r} must be number|null, got {v!r}")
        for f in STR_REQ.get(k, []):
            v = obj.get(f, "")
            if not isinstance(v, str):
                rep.fail(f"line {lineno}: field {f!r} must be a string, got {v!r}")
        if k == "t":
            allow_nan_here = nan_count is not None   # NaN already counted as WARN; skip range checks for it
            def fin(v):
                return isinstance(v, float) and not (-float("inf") < v < float("inf")) and allow_nan_here
            batt = obj.get("batt")
            if not fin(batt) and not (is_num(batt) and -1 <= batt <= 100):
                rep.fail(f"line {lineno}: field 'batt' must be a number in -1..100, got {batt!r}")
            sats = obj.get("sats")
            if not fin(sats) and not (is_num(sats) and sats >= 0):
                rep.fail(f"line {lineno}: field 'sats' must be a number >= 0, got {sats!r}")
            if not isinstance(obj.get("flying"), bool):
                rep.fail(f"line {lineno}: field 'flying' must be a boolean, got {obj.get('flying')!r}")
            lat, lon = obj.get("lat"), obj.get("lon")
            if lat is None:
                rep.warn(f"line {lineno}: lat is null (GPS unfixed)")
            elif is_num(lat) and not fin(lat) and not -90 <= lat <= 90:
                rep.fail(f"line {lineno}: lat {lat} outside -90..90")
            if lon is None:
                rep.warn(f"line {lineno}: lon is null (GPS unfixed)")
            elif is_num(lon) and not fin(lon) and not -180 <= lon <= 180:
                rep.fail(f"line {lineno}: lon {lon} outside -180..180")
        elif k == "v3d":
            pos = obj.get("pos")
            if not (isinstance(pos, list) and len(pos) == 3 and all(is_num(x) for x in pos)):
                rep.fail(f"line {lineno}: v3d 'pos' must be [n,e,u] numbers, got {pos!r}")
            if not (isinstance(obj.get("yaw"), str) or is_num(obj.get("yaw"))):
                rep.fail(f"line {lineno}: v3d 'yaw' must be a string-formatted float, got {obj.get('yaw')!r}")
            pts = obj.get("pts")
            if not isinstance(pts, list) or any(
                    not (isinstance(p, list) and len(p) == 3 and all(is_num(x) for x in p)) for p in pts):
                rep.fail(f"line {lineno}: v3d 'pts' must be a list of [n,e,u] triples")
    stream = k if isinstance(k, str) else "?"
    lines_by_kind.setdefault(stream, []).append(tv)
    return stream


def validate_file(path, allow_nan=False):
    rep = Report()
    raw = open(path, "rb").read()
    lines = raw.splitlines()
    total = len(lines)
    stats = {"total": total, "valid": 0, "nan": 0, "truncated": 0, "gaps": 0}
    if total == 0:
        rep.warn("empty file (0 lines)")
        return rep, stats
    ends_nl = raw.endswith(b"\n") or raw.endswith(b"\r\n")
    last_idx = total - 1
    lines_by_kind = {}
    img_refs = []
    nan_count = [0] if allow_nan else None
    last_valid_obj = None
    salvage = False
    for i, raw_line in enumerate(lines):
        try:
            text = raw_line.decode("utf-8")
        except UnicodeDecodeError:
            text = raw_line.decode("utf-8", "replace")
        if text.strip() == "":
            rep.warn(f"line {i + 1}: blank line inside the file")
            continue
        try:
            obj = json.loads(text, parse_constant=_reject_const)
        except NanConstant:
            stats["nan"] += 1
            if allow_nan:
                obj = json.loads(text)  # default parser accepts NaN/Infinity as floats
                _check_line(obj, obj.get("k") if isinstance(obj, dict) else None, i + 1,
                            rep, lines_by_kind, nan_count, img_refs)
                stats["valid"] += 1
                last_valid_obj = obj
                continue
            rep.fail(f"line {i + 1}: strict-JSON violation — NaN/Infinity constant "
                     f"(writer interpolated a non-finite number; fixed on master)")
            continue
        except (json.JSONDecodeError, ValueError) as e:
            at_eof = (i == last_idx) and not ends_nl
            if at_eof:
                salvage = True
                stats["truncated"] = 1
                rep.warn(f"salvage: {i} valid lines recovered, last line truncated "
                         f"({len(raw_line)} bytes: {text[:40]!r}...) — expected kill evidence")
                break
            rep.fail(f"line {i + 1}: corrupt line NOT at EOF ({e})")
            continue
        stats["valid"] += 1
        last_valid_obj = obj
        _check_line(obj, obj.get("k") if isinstance(obj, dict) else None, i + 1,
                    rep, lines_by_kind, nan_count, img_refs)
    if salvage:
        stats["valid"] = total - 1
    # kind coverage: legacy/unknown kinds -> WARN once per kind (aggregated, not per line)
    for kind in sorted(lines_by_kind):
        if kind in LEGACY_KINDS:
            rep.warn(f"legacy kind {kind!r} used, {len(lines_by_kind[kind])} lines "
                     f"({'frame+telemetry' if kind == 'f' else 'pre-schema writer'}) — accepted")
        elif kind not in CURRENT_KINDS:
            rep.warn(f"unknown kind {kind!r}, {len(lines_by_kind[kind])} lines (ignored for schema checks)")
    # per-stream monotonicity (FAIL on any decrease)
    for kind, ts in sorted(lines_by_kind.items()):
        for j in range(1, len(ts)):
            if ts[j] < ts[j - 1]:
                stats["gaps"] += 1
                rep.fail(f"stream {kind!r}: timestamps not non-decreasing at ts={ts[j]} (after {ts[j - 1]})")
    # cross-stream session window: every timestamp must lie within
    # [global_min-60s, global_max+60s] (stray/rolled clock = FAIL).
    all_ts = [t for ts in lines_by_kind.values() for t in ts]
    if all_ts:
        lo, hi = min(all_ts) - WINDOW_MS, max(all_ts) + WINDOW_MS
        for kind, ts in sorted(lines_by_kind.items()):
            for tv in ts:
                if tv < lo or tv > hi:
                    stats["gaps"] += 1
                    rep.fail(f"stream {kind!r}: timestamp {tv} outside session window "
                             f"[{lo},{hi}] (stray/rolled clock)")
    # rate sanity (WARN only)
    if len(lines_by_kind.get("t", [])) >= 20:
        ts = lines_by_kind["t"]
        med = statistics.median([b - a for a, b in zip(ts, ts[1:]) if b >= a] or [0])
        if not RATE_T[0] <= med <= RATE_T[1]:
            rep.warn(f"k='t' median dt {med:.0f} ms outside healthy {RATE_T[0]}-{RATE_T[1]} ms")
    if len(lines_by_kind.get("v3d", [])) >= 10:
        ts = lines_by_kind["v3d"]
        med = statistics.median([b - a for a, b in zip(ts, ts[1:]) if b >= a] or [0])
        if not RATE_V3D[0] <= med <= RATE_V3D[1]:
            rep.warn(f"k='v3d' median dt {med:.0f} ms outside design {RATE_V3D[0]}-{RATE_V3D[1]} ms")
    # clean-close marker
    if isinstance(last_valid_obj, dict) and last_valid_obj.get("k") == "e" and last_valid_obj.get("e") == "rec_stop":
        rep.note("closed cleanly (rec_stop marker present)")
    else:
        rep.warn("no rec_stop marker (interrupted or pre-fix recording)")
    # k='f' img refs -> sibling frames dir named after the flight
    frames_missing = set()
    for parts_ref in img_refs:
        parts = parts_ref.split("/")
        if len(parts) >= 2:
            d = os.path.join(os.path.dirname(os.path.abspath(path)), parts[-2])
            if not os.path.isdir(d):
                frames_missing.add(parts[-2])
    for d in sorted(frames_missing):
        rep.warn(f"k='f' img refs point to absent frames dir {d!r}")
    if nan_count and nan_count[0]:
        stats["nan"] = nan_count[0]
    return rep, stats


def fmt_stats(s):
    return (f"lines={s['total']} valid={s['valid']} nan={s['nan']} "
            f"truncated={s['truncated']} stream-gaps={s['gaps']}")


def main():
    ap = argparse.ArgumentParser(description="strict validator for flight-recording JSONL")
    ap.add_argument("paths", nargs="+", metavar="FILE_or_DIR")
    ap.add_argument("--quiet", action="store_true", help="hide per-file PASS lines")
    ap.add_argument("--allow-nan", action="store_true",
                    help="downgrade NaN/Infinity lines from FAIL to WARN (legacy corpus)")
    args = ap.parse_args()
    files = []
    for p in args.paths:
        if os.path.isdir(p):
            files.extend(sorted(glob.glob(os.path.join(p, "*.jsonl"))))
        else:
            files.append(p)
    n_pass = n_warn = n_fail = 0
    failed_files = []
    for path in files:
        rep, stats = validate_file(path, allow_nan=args.allow_nan)
        status = rep.status
        name = os.path.basename(path)
        if status == "FAIL":
            n_fail += 1
            failed_files.append(name)
        elif status == "PASS(warn)":
            n_warn += 1
        else:
            n_pass += 1
        show = status != "PASS" or not args.quiet
        if show:
            print(f"{status:10s} {name}  {fmt_stats(stats)}")
        if status == "FAIL":
            for e in rep.errors[:5]:
                print(f"    ERROR: {e}")
            if len(rep.errors) > 5:
                print(f"    ... {len(rep.errors) - 5} more errors")
        if status != "PASS":
            for w in rep.warnings[:3]:
                print(f"    warn: {w}")
            if len(rep.warnings) > 3:
                print(f"    ... {len(rep.warnings) - 3} more warnings")
        for m in rep.info:
            if show:
                print(f"    info: {m}")
    print(f"SUMMARY files={len(files)} pass={n_pass} warn={n_warn} fail={n_fail}")
    if failed_files:
        print("failed: " + ", ".join(failed_files))
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
