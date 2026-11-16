#!/usr/bin/env python3
"""rec1_to_fpvlog.py — convert a REC-1 recorder flight jsonl (k:'f' lines) to fpvlog/1.

Follows SPEC_fpvlog.md FROZEN v1.0 exactly (validator: viz/validate_fpvlog.py).
Usage: rec1_to_fpvlog.py FLIGHT.jsonl [FRAMES_DIR] [-o OUT.fpvlog.jsonl]
FRAMES_DIR defaults to trying <jsonl dir>/frames/<base>/ (phone layout) then <jsonl dir>/<base>/
(sink layout flights/<flightBase>/). Output frames are COPIED to <out dir>/frames/ so the
spec-mandated img paths "frames/frame_<ms>.jpg" resolve relative to the log.

Assumptions (baked into the output — read before trusting the geometry):
* lat/lon -> local metres, equirectangular around the FIRST valid fix:
    x = (lat - lat0) * 111320                 (north, m)
    y = (lon - lon0) * 111320 * cos(lat0)     (east, m)
    z = -altM                                 (NED: down = -altitude)
* quaternion [w,x,y,z] from DJI attitude in degrees (pitch nose-up +, roll right-wing +,
  yaw N-of-E clockwise, NED frame with z down):
    q = qYaw(z) * qPitch(y) * qRoll(x)        composed in exactly that order
  (body-fixed yaw-about-down, then pitch-about-right, then roll-about-forward).
* cam intrinsics are PLACEHOLDERS (fx=fy=641 at 960x540 ~= 60 deg hfov): replace with a real
  calibration before any metric use. mode stays the default 'fpv' (omitted): camera rotation =
  body yaw + header cam.pitch_deg, pitch_deg = gimbal pitch of the first written frame.
* Frames with missing / zero / non-finite lat or lon are SKIPPED and the count printed; frames
  whose t does not strictly ascend are also skipped (validator demands strict ascension).
"""
import argparse
import json
import math
import os
import shutil
import sys

M_PER_DEG = 111_320.0


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw]


def euler_q(yaw_deg, pitch_deg, roll_deg):
    """q = qYaw(+z down) * qPitch(+y right) * qRoll(+x forward), NED, DJI signs."""
    def aa(axis, deg):
        h = math.radians(deg) / 2.0
        return [math.cos(h), axis[0] * math.sin(h), axis[1] * math.sin(h), axis[2] * math.sin(h)]
    q = qmul(qmul(aa((0, 0, 1), yaw_deg), aa((0, 1, 0), pitch_deg)), aa((1, 0, 0), roll_deg))
    n = math.sqrt(sum(v * v for v in q))
    return [round(v / n, 6) for v in q]


def valid_fix(fr):
    lat, lon = fr.get("lat"), fr.get("lon")
    if not isinstance(lat, (int, float)) or not isinstance(lon, (int, float)):
        return False
    return math.isfinite(lat) and math.isfinite(lon) and (lat, lon) != (0.0, 0.0)


def main():
    ap = argparse.ArgumentParser(description="REC-1 flight jsonl -> fpvlog/1")
    ap.add_argument("flight", help="flight_<...>.jsonl containing k:'f' lines")
    ap.add_argument("frames_dir", nargs="?", default=None,
                    help="dir with frame_<ms>.jpg (default: try flights/frames/<base>/ then <base>/)")
    ap.add_argument("-o", "--out", default=None, help="output path (default <input-basename>.fpvlog.jsonl)")
    args = ap.parse_args()

    base = os.path.basename(args.flight)
    base = base[:-6] if base.endswith(".jsonl") else base
    out = args.out or (args.flight[:-6] if args.flight.endswith(".jsonl") else args.flight) + ".fpvlog.jsonl"
    out_dir = os.path.dirname(os.path.abspath(out))
    idir = os.path.dirname(os.path.abspath(args.flight))
    cands = [args.frames_dir] if args.frames_dir else [os.path.join(idir, "frames", base), os.path.join(idir, base)]
    fdir = next((c for c in cands if c and os.path.isdir(c)), None)
    if fdir is None:
        sys.exit(f"no frames dir found (tried: {', '.join(str(c) for c in cands)})")
    out_frames = os.path.join(out_dir, "frames")
    os.makedirs(out_frames, exist_ok=True)

    frames = []
    with open(args.flight) as f:
        for raw in f:
            raw = raw.strip()
            if not raw:
                continue
            try:
                r = json.loads(raw)
            except json.JSONDecodeError:
                continue
            if r.get("k") == "f":
                frames.append(r)
    frames.sort(key=lambda r: r.get("t", 0))

    lines_out = []
    seq = 0
    t0 = 0.0   # epoch s of the first written frame; set together with origin below before any use
    first_gimbal = 0.0
    origin = None
    prev_t = None
    n_no_fix = n_no_file = n_time = 0
    for fr in frames:
        ms = fr.get("t")
        if not isinstance(ms, (int, float)):
            n_time += 1
            continue
        if not valid_fix(fr) or not isinstance(fr.get("alt"), (int, float)) \
                or not all(isinstance(fr.get(k), (int, float)) for k in ("pitch", "roll", "yaw")):
            n_no_fix += 1
            continue
        if origin is None:
            origin = (fr["lat"], fr["lon"])
            t0 = ms / 1000.0
            first_gimbal = fr.get("gimbal") if isinstance(fr.get("gimbal"), (int, float)) else 0.0
        t = round(ms / 1000.0 - t0, 3)
        if prev_t is not None and not (t > prev_t):
            n_time += 1
            continue
        src = os.path.join(fdir, f"frame_{int(ms)}.jpg")
        if not os.path.isfile(src):
            n_no_file += 1
            continue
        shutil.copyfile(src, os.path.join(out_frames, f"frame_{int(ms)}.jpg"))
        lat0, lon0 = origin
        prev_t = t
        seq += 1
        lines_out.append(json.dumps({
            "rec": "f", "seq": seq, "t": t,
            "pose": {"p": [round((fr["lat"] - lat0) * M_PER_DEG, 4),
                           round((fr["lon"] - lon0) * M_PER_DEG * math.cos(math.radians(lat0)), 4),
                           round(-fr["alt"], 4)],
                     "q": euler_q(fr["yaw"], fr["pitch"], fr["roll"])},
            "img": f"frames/frame_{int(ms)}.jpg",
            "tag": f"REC-1 {base} pose=DJI fused telemetry",
        }, separators=(",", ":"), sort_keys=False))

    if seq == 0:
        sys.exit("no frames with a valid fix found — nothing written")
    hdr = json.dumps({"rec": "hdr", "v": 1, "name": base, "t0": t0, "world": "NED", "cell": 0.2,
                      "cam": {"w": 960, "h": 540, "fx": 641.0, "fy": 641.0, "cx": 480.0, "cy": 270.0,
                              "pitch_deg": first_gimbal}}, separators=(",", ":"))
    with open(out, "w") as f:
        f.write(hdr + "\n")
        for ln in lines_out:
            f.write(ln + "\n")
    print(f"wrote {out}: {seq} frames, skipped no-fix={n_no_fix} missing-file={n_no_file} time={n_time}")


if __name__ == "__main__":
    main()
