#!/usr/bin/env python3
"""
3D Voxel World + Planned vs. Truth Flight Path Renderer (9:16 Instagram Reels 1080x1920).

Reads any Drone Relay `flight_*.jsonl` (0.16.0-voxel3d+ includes `k:"v3d"` 3D voxels;
older flights still render the full 3D ground grid + truth flown path + planned/shielded path):
  - 3D Voxel World (`k:"v3d"`): height-colored 3D obstacles (trees, house, limbs)
  - Truth 3D Path (`k:"t"`): glowing emerald ribbon of actual GPS+baro 3D trajectory
  - Planned Path (`k:"c"`): glowing amber predicted 2s path from proposed (pf,pr,pd) vs cyan sent (sf,sr,sd)
  - Safe-zone 1080x1920 HUD with legend + live altitude / speed / voxel count

Usage:
  python3 tools/render_3d_voxel_reel.py \
      --flight ~/dji-relay-logs/flights/flight_20261201_152013.jsonl \
      --out ~/ig-clips/flight_3d_world_reel.mp4 \
      --cover-out ~/ig-clips/flight_3d_world_cover.png \
      --speed 4.0 --max-sec 15
"""
import argparse
import glob
import json
import math
import os
import shutil
import subprocess
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1080, 1920
SAFE_X0, SAFE_X1 = 72, 936
SAFE_Y0, SAFE_Y1 = 278, 1240


def find_ffmpeg() -> str:
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    cands = sorted(glob.glob(str(Path.home() / ".venvs/*/lib/python*/site-packages/imageio_ffmpeg/binaries/ffmpeg-*")))
    if cands:
        return cands[-1]
    raise RuntimeError("ffmpeg binary not found")


def load_font(size: int, mono: bool = False) -> ImageFont.FreeTypeFont:
    cands = (
        ["/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf"]
        if mono
        else ["/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"]
    )
    for p in cands:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def latlon_to_ne(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    dn = (lat - lat0) * 111132.92
    de = (lon - lon0) * 111319.49 * math.cos(math.radians(lat0))
    return dn, de


def parse_flight(path: Path):
    telem, cmds, voxels = [], [], []
    lat0 = lon0 = None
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
            if k == "t":
                lat, lon = r.get("lat"), r.get("lon")
                if isinstance(lat, (int, float)) and isinstance(lon, (int, float)) and math.isfinite(lat) and math.isfinite(lon) and lat != 0.0:
                    if lat0 is None:
                        lat0, lon0 = lat, lon
                    n, e = latlon_to_ne(lat0, lon0, lat, lon)
                    telem.append({
                        "t": float(r["t"]),
                        "n": n, "e": e, "z": max(0.0, float(r.get("alt", 0.0) or 0.0)),
                        "yaw": float(r.get("yaw", 0.0) or 0.0),
                        "spd": math.hypot(float(r.get("vn", 0.0) or 0.0), float(r.get("ve", 0.0) or 0.0)),
                        "batt": int(r.get("batt", 0) or 0),
                    })
            elif k == "c":
                cmds.append({
                    "t": float(r["t"]),
                    "mode": str(r.get("mode", "")),
                    "pf": float(r.get("pf", 0.0) or 0.0),
                    "pr": float(r.get("pr", 0.0) or 0.0),
                    "pd": float(r.get("pd", 0.0) or 0.0),
                    "sf": float(r.get("sf", 0.0) or 0.0),
                    "sr": float(r.get("sr", 0.0) or 0.0),
                    "sd": float(r.get("sd", 0.0) or 0.0),
                    "why": str(r.get("why", "") or ""),
                })
            elif k == "v3d":
                pts = r.get("pts", [])
                if pts:
                    voxels.append({"t": float(r["t"]), "pts": np.array(pts, dtype=np.float32)})
    return telem, cmds, voxels


def body_to_ne(fwd: float, right: float, yaw_deg: float) -> tuple[float, float]:
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return fwd * c - right * s, fwd * s + right * c


def project_3d(pts_neu: np.ndarray, cam_pos: np.ndarray, cam_target: np.ndarray, fx: float = 950.0):
    """Simple pinhole projection (world: N=x, E=y, Up=z) -> (u, v, depth) in 1080x1920."""
    fwd = cam_target - cam_pos
    fwd /= max(1e-6, np.linalg.norm(fwd))
    up_w = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    right = np.cross(fwd, up_w)
    rn = np.linalg.norm(right)
    right = right / rn if rn > 1e-6 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
    up = np.cross(right, fwd)

    rel = pts_neu - cam_pos[None, :]
    z_c = rel @ fwd
    x_c = rel @ right
    y_c = rel @ up

    valid = z_c > 0.3
    u = (W * 0.48) + fx * (x_c / np.where(valid, z_c, 1.0))
    v = (H * 0.46) - fx * (y_c / np.where(valid, z_c, 1.0))
    return u, v, z_c, valid


def height_color_bgr(z: float) -> tuple[int, int, int]:
    """Height-coded palette: low=teal, flight-band=cyan/amber, high=violet."""
    if z < 1.2:
        return (180, 210, 80)
    if z < 2.6:
        return (60, 200, 255)   # amber/orange for flight-band obstacles
    return (230, 120, 210)


def main():
    ap = argparse.ArgumentParser(description="Render 3D Voxel World + Planned vs Truth Path Reel (9:16)")
    ap.add_argument("--flight", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cover-out", type=Path, default=None)
    ap.add_argument("--hook", default="3D World Built Live by a $300 Drone")
    ap.add_argument("--speed", type=float, default=4.0, help="Playback speedup (default 4x)")
    ap.add_argument("--max-sec", type=float, default=14.0)
    args = ap.parse_args()

    telem, cmds, voxels = parse_flight(args.flight)
    if len(telem) < 5:
        raise RuntimeError(f"Not enough GPS telemetry in {args.flight}")

    t_start, t_end = telem[0]["t"], telem[-1]["t"]
    dur_s = (t_end - t_start) / 1000.0
    fps = 30.0
    out_dur = min(args.max_sec, dur_s / args.speed)
    n_frames = max(30, int(out_dur * fps))

    # Build persistent accumulated voxel cloud (unique 0.25m bins) as flight progresses
    accum_voxels: dict[tuple[int, int, int], tuple[float, float, float]] = {}
    v_idx = 0
    t_idx = 0
    c_idx = 0

    fonts = {
        "hook": load_font(36, mono=False),
        "tag": load_font(19, mono=True),
        "mono": load_font(21, mono=True),
        "mono_lg": load_font(24, mono=True),
    }

    ffmpeg = find_ffmpeg()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen(
        [
            ffmpeg, "-y",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", f"{fps:.2f}", "-i", "-",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(args.out),
        ],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
    )

    trail_pts = []
    cover_saved = False
    try:
        for fi in range(n_frames):
            sim_t = t_start + (fi / fps) * args.speed * 1000.0
            while t_idx + 1 < len(telem) and telem[t_idx + 1]["t"] <= sim_t:
                t_idx += 1
                tp = telem[t_idx]
                trail_pts.append([tp["n"], tp["e"], tp["z"]])
            while c_idx + 1 < len(cmds) and cmds[c_idx + 1]["t"] <= sim_t:
                c_idx += 1
            while v_idx < len(voxels) and voxels[v_idx]["t"] <= sim_t:
                for p in voxels[v_idx]["pts"]:
                    key = (int(round(p[0] * 4)), int(round(p[1] * 4)), int(round(p[2] * 4)))
                    accum_voxels[key] = (float(p[0]), float(p[1]), float(p[2]))
                v_idx += 1

            cur = telem[t_idx]
            if not trail_pts:
                trail_pts.append([cur["n"], cur["e"], cur["z"]])
            cur_cmd = cmds[c_idx] if cmds else None

            # Dark sleek slate canvas
            frame = np.full((H, W, 3), (18, 13, 10), dtype=np.uint8)

            # Smoothly orbiting 3rd-person chase camera
            az = math.radians(cur["yaw"] + 150.0 + fi * 0.22)
            cam_dist = 11.5
            cam_pos = np.array([
                cur["n"] + cam_dist * math.cos(az),
                cur["e"] + cam_dist * math.sin(az),
                max(5.5, cur["z"] + 4.8),
            ], dtype=np.float32)
            cam_target = np.array([cur["n"], cur["e"], cur["z"] * 0.7], dtype=np.float32)

            # 1. Ground 2 m grid around drone
            gn0 = int(cur["n"] // 2) * 2
            ge0 = int(cur["e"] // 2) * 2
            for g in range(-14, 16, 2):
                line_pts = np.array([[gn0 + g, ge0 - 14, 0.0], [gn0 + g, ge0 + 14, 0.0]], dtype=np.float32)
                u, v, _, ok = project_3d(line_pts, cam_pos, cam_target)
                if ok.all():
                    cv2.line(frame, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (38, 32, 26), 1, cv2.LINE_AA)
                line_pts2 = np.array([[gn0 - 14, ge0 + g, 0.0], [gn0 + 14, ge0 + g, 0.0]], dtype=np.float32)
                u2, v2, _, ok2 = project_3d(line_pts2, cam_pos, cam_target)
                if ok2.all():
                    cv2.line(frame, (int(u2[0]), int(v2[0])), (int(u2[1]), int(v2[1])), (38, 32, 26), 1, cv2.LINE_AA)

            # 2. 3D Voxel World obstacles (if recorded)
            if accum_voxels:
                v_arr = np.array(list(accum_voxels.values()), dtype=np.float32)
                u, v, zc, ok = project_3d(v_arr, cam_pos, cam_target)
                for idx_p in np.where(ok)[0]:
                    px, py = int(u[idx_p]), int(v[idx_p])
                    if 0 <= px < W and 0 <= py < H:
                        rad = max(2, min(7, int(30.0 / max(1.0, zc[idx_p]))))
                        cv2.circle(frame, (px, py), rad, height_color_bgr(float(v_arr[idx_p, 2])), -1, cv2.LINE_AA)

            # 3. Truth flown 3D trajectory (glowing emerald) + ground shadow
            t_arr = np.array(trail_pts, dtype=np.float32)
            sh_arr = t_arr.copy(); sh_arr[:, 2] = 0.0
            us, vs, _, oks = project_3d(sh_arr, cam_pos, cam_target)
            ut, vt, _, okt = project_3d(t_arr, cam_pos, cam_target)
            for j in range(1, len(t_arr)):
                if oks[j - 1] and oks[j]:
                    cv2.line(frame, (int(us[j - 1]), int(vs[j - 1])), (int(us[j]), int(vs[j])), (30, 75, 45), 2, cv2.LINE_AA)
                if okt[j - 1] and okt[j]:
                    cv2.line(frame, (int(ut[j - 1]), int(vt[j - 1])), (int(ut[j]), int(vt[j])), (110, 255, 130), 4, cv2.LINE_AA)

            # 4. Planned vs Shielded 2-second predicted path arrows ahead of drone
            d_pt = np.array([[cur["n"], cur["e"], cur["z"]]], dtype=np.float32)
            ud, vd, _, okd = project_3d(d_pt, cam_pos, cam_target)
            if okd[0]:
                dx, dy = int(ud[0]), int(vd[0])
                if cur_cmd is not None:
                    # Proposed plan vector (amber)
                    pn, pe = body_to_ne(cur_cmd["pf"], cur_cmd["pr"], cur["yaw"])
                    plan_end = np.array([[cur["n"] + pn * 2.5, cur["e"] + pe * 2.5, max(0.2, cur["z"] - cur_cmd["pd"] * 2.0)]], dtype=np.float32)
                    up, vp, _, okp = project_3d(plan_end, cam_pos, cam_target)
                    if okp[0]:
                        cv2.arrowedLine(frame, (dx, dy), (int(up[0]), int(vp[0])), (40, 195, 255), 5, cv2.LINE_AA, tipLength=0.25)
                    # Sent/shielded vector (cyan)
                    sn, se = body_to_ne(cur_cmd["sf"], cur_cmd["sr"], cur["yaw"])
                    sent_end = np.array([[cur["n"] + sn * 2.5, cur["e"] + se * 2.5, max(0.2, cur["z"] - cur_cmd["sd"] * 2.0)]], dtype=np.float32)
                    uq, vq, _, okq = project_3d(sent_end, cam_pos, cam_target)
                    if okq[0]:
                        cv2.arrowedLine(frame, (dx, dy), (int(uq[0]), int(vq[0])), (255, 235, 30), 3, cv2.LINE_AA, tipLength=0.28)
                # Drone marker
                cv2.circle(frame, (dx, dy), 10, (255, 255, 255), -1, cv2.LINE_AA)
                cv2.circle(frame, (dx, dy), 14, (0, 230, 255), 2, cv2.LINE_AA)

            # 5. Safe-zone HUD overlay (PIL)
            img = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).convert("RGBA")
            ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
            d = ImageDraw.Draw(ov)

            d.rounded_rectangle([SAFE_X0, 278, SAFE_X1, 412], radius=18, fill=(8, 14, 24, 210), outline=(0, 229, 255, 160), width=2)
            d.text((SAFE_X0 + 20, 294), "3D VOXEL WORLD · PLAN VS TRUTH", font=fonts["tag"], fill=(120, 245, 255, 255))
            d.text((SAFE_X0 + 20, 330), args.hook, font=fonts["hook"], fill=(248, 252, 255, 255))

            hy0, hy1 = 1045, 1235
            d.rounded_rectangle([SAFE_X0, hy0, SAFE_X1, hy1], radius=18, fill=(8, 14, 24, 220), outline=(0, 229, 255, 150), width=2)
            mode = cur_cmd["mode"] if cur_cmd else "FLIGHT"
            elapsed = (sim_t - t_start) / 1000.0
            d.text((SAFE_X0 + 20, hy0 + 16), f"MODE: {mode}   ALT {cur['z']:4.1f}m   SPD {cur['spd']:4.2f}m/s", font=fonts["mono_lg"], fill=(0, 235, 255, 255))
            d.text((SAFE_X0 + 20, hy0 + 56), f"3D VOXELS: {len(accum_voxels)}   BATT: {cur['batt']}%   T+{elapsed:05.1f}s ({args.speed:.0f}x)", font=fonts["mono"], fill=(220, 236, 250, 255))
            # Legend
            d.rectangle([SAFE_X0 + 20, hy0 + 104, SAFE_X0 + 44, hy0 + 120], fill=(130, 255, 110, 255))
            d.text((SAFE_X0 + 54, hy0 + 100), "TRUTH PATH", font=fonts["mono"], fill=(160, 255, 150, 255))
            d.rectangle([SAFE_X0 + 250, hy0 + 104, SAFE_X0 + 274, hy0 + 120], fill=(255, 195, 40, 255))
            d.text((SAFE_X0 + 284, hy0 + 100), "PLANNED", font=fonts["mono"], fill=(255, 210, 90, 255))
            d.rectangle([SAFE_X0 + 445, hy0 + 104, SAFE_X0 + 469, hy0 + 120], fill=(30, 235, 255, 255))
            d.text((SAFE_X0 + 479, hy0 + 100), "SHIELDED", font=fonts["mono"], fill=(100, 240, 255, 255))
            d.text((SAFE_X0 + 20, hy0 + 144), "Real DJI Mavic Mini · 115 KB ONNX · 96 KB 3D Voxel Map", font=fonts["mono"], fill=(165, 195, 225, 255))

            out_bgr = cv2.cvtColor(np.array(Image.alpha_composite(img, ov).convert("RGB")), cv2.COLOR_RGB2BGR)
            proc.stdin.write(out_bgr.tobytes())
            if args.cover_out and not cover_saved and fi >= int(n_frames * 0.65):
                args.cover_out.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.cover_out), out_bgr[220:1570, 0:1080])
                cover_saved = True
    finally:
        proc.stdin.close()
        err = proc.stderr.read().decode("utf-8", errors="replace")
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg failed ({rc}): {err[-400:]}")
    print(f"RENDER_3D_OK frames={n_frames} out={args.out} ({args.out.stat().st_size // 1024} KB) voxels={len(accum_voxels)}")


if __name__ == "__main__":
    main()
