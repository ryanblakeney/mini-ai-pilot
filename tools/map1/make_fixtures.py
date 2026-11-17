#!/usr/bin/env python3
"""MAP-1 fixture generator (private sim data — never publish).

Regenerates BOTH replay fixtures consumed by the JVM tests
(app/src/test/java/com/ryan/dronerelay/map/Map1Fixtures.kt):

  synthetic.manifest.tsv + synthetic_depth.f32
      Analytic 60-frame 5 Hz flight in a room (MAP1_GUIDE.md step 7 / M5_DESIGN §4):
      floor down[0..0.3], north wall n=6.0..6.3, east wall e=10.0..10.3,
      box n[3..3.5] x e[2..2.5] x down[-1..0]; parity camera hFOV 73.7 deg, 64x36.

  m2_replay.manifest.tsv + m2_depth.f32
      The recorded M2 sim capture (poses.tsv + AirSim GT depths subsampled
      [::20,::20] to 36x64, FOV 90 -> fx=fy=32).

Fixture format (custom, no JSON dep): manifest TSV whose '#' lines are
`# key value` headers (MAP1FIX v1, w, h, fx, fy, cx, cy, frames, depth, and
`# gt <name> <args...>` ground-truth lines), then one line per frame:
`tMs north east down yawDeg camPitchDeg` (tMs integer ms). Depth file is raw
little-endian float32, frames*h*w values, row-major per frame; +inf = sky.

Usage:
  python3 tools/map1/make_fixtures.py            # generate both fixtures
  python3 tools/map1/make_fixtures.py --check    # verify existing files byte-for-byte

Deterministic: same inputs -> identical sha256 outputs. numpy + stdlib only.
"""
import argparse
import hashlib
import math
import os
import struct
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_OUT = os.path.join(REPO, "app", "src", "test", "resources", "map1")
DEFAULT_M2 = "/home/ryan/.hermes/plans/fpv-vision/mapping/m2_20261110/capture"

W, H = 64, 36
M2_POSES_MIN_STEP = 0  # poses.tsv rows with step >= 0 are kept


# ---------------------------------------------------------------- camera model
def basis(psi_deg, b_deg):
    """World NED camera basis per M5_DESIGN §4 (yaw clockwise from north, negative pitch = down)."""
    psi = np.asarray(psi_deg, dtype=np.float64) * math.pi / 180.0
    b = np.asarray(b_deg, dtype=np.float64) * math.pi / 180.0
    f = np.stack([np.cos(psi) * np.cos(b), np.sin(psi) * np.cos(b), -np.sin(b)], axis=-1)
    r = np.stack([-np.sin(psi), np.cos(psi), np.zeros_like(b)], axis=-1)
    d = np.cross(f, r)  # camera-down axis
    return f, r, d


def pixel_rays(fx, fy, cx, cy, w=W, h=H):
    """Unit-ish camera rays (u, v, 1) per pixel: row-major (h, w, 3)."""
    row, col = np.meshgrid(np.arange(h), np.arange(w), indexing="ij")
    u = (col + 0.5 - cx) / fx
    v = (row + 0.5 - cy) / fy
    return u, v


def world_dirs(psi_deg, b_deg, fx, fy, cx, cy, w=W, h=H):
    """Normalized world ray direction per pixel: (h, w, 3), dir = normalize(u*r + v*d + f)."""
    f, r, d = basis(psi_deg, b_deg)
    u, v = pixel_rays(fx, fy, cx, cy, w, h)
    dirs = (u[..., None] * r) + (v[..., None] * d) + f
    return dirs / np.linalg.norm(dirs, axis=-1, keepdims=True)


def ray_aabb_min_t(origin, dirs, boxes):
    """Vectorised slab test: per-ray minimum entry distance > 0 over AABBs (n0,n1,e0,e1,d0,d1).

    Returns float array shaped dirs.shape[:-1]; +inf where no box is hit ahead of origin.
    """
    o = np.asarray(origin, dtype=np.float64).reshape((1, 1, 3))
    best = np.full(dirs.shape[:-1], np.inf)
    eps = 1e-12
    for box in boxes:
        lo = np.array([box[0], box[2], box[4]])  # (n0, e0, d0)
        hi = np.array([box[1], box[3], box[5]])  # (n1, e1, d1)
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - o) / dirs
            t2 = (hi - o) / dirs
        lo_t = np.minimum(t1, t2)
        hi_t = np.maximum(t1, t2)
        par = np.abs(dirs) < eps                       # axis-parallel rays
        inside = (o >= lo) & (o <= hi)
        lo_t = np.where(par, np.where(inside, -np.inf, np.inf), lo_t)
        hi_t = np.where(par, np.where(inside, np.inf, -np.inf), hi_t)
        entry = lo_t.max(axis=-1)
        exit_ = hi_t.min(axis=-1)
        hit = (entry < exit_) & (exit_ > 0)
        t = np.where(entry > 0, entry, exit_)          # origin inside slab span -> exit
        t = np.where(hit & (t > 0), t, np.inf)
        best = np.minimum(best, t)
    return best


# ---------------------------------------------------------------- synthetic
SYN_BOXES = [
    (-10.0, 14.0, -10.0, 14.0, 0.0, 0.3),      # floor
    (6.0, 6.3, -8.0, 8.0, -3.0, 0.0),          # north wall
    (-8.0, 8.0, 10.0, 10.3, -3.0, 0.0),        # east wall
    (3.0, 3.5, 2.0, 2.5, -1.0, 0.0),           # 1 m box
]
SYN_GT = [
    "gt wall_north 6.0",
    "gt wall_east 10.0",
    "gt floor_down 0.0",
    "gt box 3.0 3.5 2.0 2.5 -1.0 0.0",
]


def synthetic_flight():
    """60 frames @ 5 Hz: hover, fly north to n=4.5, hold, yaw 90 deg, hover (MAP1_GUIDE step 7)."""
    frames = []  # (tMs, n, e, d, yaw, pitch)
    for i in range(60):
        t = i * 200
        if i <= 9:
            n, yaw = 0.0, 0.0
        elif i <= 34:
            n, yaw = 4.5 * (i - 10) / 24.0, 0.0
        elif i <= 39:
            n, yaw = 4.5, 0.0
        elif i <= 49:
            n, yaw = 4.5, 90.0 * (i - 40) / 9.0
        else:
            n, yaw = 4.5, 90.0
        frames.append((t, n, 0.0, -1.5, yaw, 0.0))
    return frames


def gen_synthetic():
    fx = (W / 2.0) / math.tan(math.radians(73.7) / 2.0)
    cx, cy = 32.0, 18.0
    frames = synthetic_flight()
    depths = np.empty((len(frames), H, W), dtype=np.float32)
    for k, (t, n, e, d, yaw, pitch) in enumerate(frames):
        dirs = world_dirs(yaw, pitch, fx, fx, cx, cy)
        dist = ray_aabb_min_t((n, e, d), dirs, SYN_BOXES)
        depths[k] = dist.astype(np.float32)
    header = [
        "MAP1FIX v1", f"w {W}", f"h {H}", f"fx {fx!r}", f"fy {fx!r}",
        f"cx {cx!r}", f"cy {cy!r}", f"frames {len(frames)}",
        "depth synthetic_depth.f32", *SYN_GT,
    ]
    lines = [f"# {h}" for h in header]
    lines += [f"{t} {n!r} {e!r} {d!r} {yaw!r} {pitch!r}" for (t, n, e, d, yaw, pitch) in frames]
    manifest = "\n".join(lines) + "\n"
    return manifest, depths.reshape(-1).tobytes()


# ---------------------------------------------------------------- m2 replay
def quat_yaw_pitch(qw, qx, qy, qz):
    """AirSim NED camera==body: yaw deg = atan2(2(qw qz + qx qy), 1-2(qy^2+qz^2));
    camPitchDeg = asin(-clamp(2(qx qz - qw qy))) (negative = down)."""
    yaw = math.degrees(math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
    pitch = math.degrees(math.asin(-max(-1.0, min(1.0, 2.0 * (qx * qz - qw * qy)))))
    return yaw, pitch


def gen_m2(capture_dir):
    poses_path = os.path.join(capture_dir, "poses.tsv")
    rows = []
    with open(poses_path) as fh:
        for line in fh:
            parts = line.split()
            if len(parts) < 9:
                continue
            try:
                step = int(float(parts[0]))
            except ValueError:
                continue  # header line if the capture ever grows one
            if step < M2_POSES_MIN_STEP:
                continue
            depth_path = os.path.join(capture_dir, "depths", f"step_{step:05d}_depth.npy")
            if not os.path.exists(depth_path):
                continue
            rows.append((step, *map(float, parts[1:9]), depth_path))
    if not rows:
        raise SystemExit(f"no usable pose+depth pairs found under {capture_dir}")
    ts0 = rows[0][1]
    frames_txt, chunks = [], []
    for (step, ts, x, y, z, qw, qx, qy, qz, depth_path) in rows:
        sub = np.load(depth_path)[::20, ::20].astype(np.float32)
        if sub.shape != (H, W):
            raise SystemExit(f"{depth_path}: subsample shape {sub.shape} != ({H}, {W})")
        sub = np.where(np.isnan(sub), np.inf, sub)  # keep +inf sky, coerce NaN -> inf
        yaw, pitch = quat_yaw_pitch(qw, qx, qy, qz)
        t = round((ts - ts0) * 1000.0)
        frames_txt.append(f"{t} {x!r} {y!r} {z!r} {yaw!r} {pitch!r}")
        chunks.append(sub.reshape(-1).tobytes())
    header = [
        "MAP1FIX v1", f"w {W}", f"h {H}", "fx 32.0", "fy 32.0",
        "cx 32.0", "cy 18.0", f"frames {len(rows)}", "depth m2_replay_depth.f32",
    ]
    manifest = "\n".join([f"# {h}" for h in header] + frames_txt) + "\n"
    return manifest, b"".join(chunks)


# ---------------------------------------------------------------- self-check
def self_check(depth_bytes, n_frames):
    """Synthetic frame 0 centre pixels must see the north wall at 6.0 +/- 0.05 m."""
    arr = np.frombuffer(depth_bytes, dtype="<f4").reshape(n_frames, H, W)
    ok = True
    for row in (17, 18):
        for col in (31, 32):
            d = float(arr[0, row, col])
            status = "OK" if abs(d - 6.0) <= 0.05 else "FAIL"
            if status == "FAIL":
                ok = False
            print(f"  self-check f0[{row},{col}] = {d:.4f} m (expect 6.0 +/- 0.05) [{status}]")
    if not ok:
        raise SystemExit("self-check FAILED: synthetic centre depth != wall distance")


def sha256(b):
    return hashlib.sha256(b).hexdigest()


def write_pair(out_dir, base, manifest, depth, expected_depth_bytes):
    if len(depth) != expected_depth_bytes:
        raise SystemExit(f"{base}: depth {len(depth)} B != expected {expected_depth_bytes} B")
    man_p = os.path.join(out_dir, f"{base}.manifest.tsv")
    dep_p = os.path.join(out_dir, f"{base}_depth.f32")
    with open(man_p, "w", newline="\n") as fh:
        fh.write(manifest)
    with open(dep_p, "wb") as fh:
        fh.write(depth)
    print(f"  {man_p} ({os.path.getsize(man_p)} B, sha256 {sha256(manifest.encode())})")
    print(f"  {dep_p} ({len(depth)} B, sha256 {sha256(depth)})")


def check_pair(out_dir, base, manifest, depth):
    man_p = os.path.join(out_dir, f"{base}.manifest.tsv")
    dep_p = os.path.join(out_dir, f"{base}_depth.f32")
    ok = True
    for path, expect in ((man_p, manifest.encode()), (dep_p, depth)):
        if not os.path.exists(path):
            print(f"  MISSING {path}")
            ok = False
            continue
        actual = open(path, "rb").read()
        same = actual == expect
        ok = ok and same
        print(f"  {'OK  ' if same else 'DIFF'} {path} ({len(actual)} B, sha256 {sha256(actual)})")
    if not ok:
        raise SystemExit("--check FAILED: on-disk fixtures differ from regenerated ones")


def main():
    ap = argparse.ArgumentParser(description="Generate MAP-1 replay fixtures (see module docstring)")
    ap.add_argument("--out", default=DEFAULT_OUT, help="fixture output dir (test resources)")
    ap.add_argument("--m2", default=DEFAULT_M2, help="M2 capture dir (poses.tsv + depths/)")
    ap.add_argument("--check", action="store_true", help="verify existing outputs instead of writing")
    args = ap.parse_args()

    syn_man, syn_dep = gen_synthetic()
    self_check(syn_dep, 60)
    m2_man, m2_dep = gen_m2(args.m2)
    print(f"m2_replay: {len(m2_dep) // (H * W * 4)} frames kept, "
          f"{len(m2_dep)} B depth (NaN coerced to +inf, +inf sky kept as-is)")

    if args.check:
        print("check synthetic:")
        check_pair(args.out, "synthetic", syn_man, syn_dep)
        print("check m2_replay:")
        check_pair(args.out, "m2_replay", m2_man, m2_dep)
        print("OK: existing fixtures are byte-identical to regenerated ones")
    else:
        os.makedirs(args.out, exist_ok=True)
        print("wrote synthetic:")
        write_pair(args.out, "synthetic", syn_man, syn_dep, 60 * H * W * 4)
        print("wrote m2_replay:")
        write_pair(args.out, "m2_replay", m2_man, m2_dep, 47 * H * W * 4)


if __name__ == "__main__":
    main()
