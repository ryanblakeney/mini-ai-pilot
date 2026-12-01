#!/usr/bin/env python3
"""
AirSim RL Training 3D World + Path Creation Reel Renderer (9:16 Instagram Reels 1080x1920).

Renders any Phase 3 / Phase 4 AirSim training episode (`ep0.json` + `bc_ep0.npz`, plus
optional `frames_ep0/f%05d.jpg` when recorded with `--record 1`):
  - Split-screen mode (when `frames_ep0/` is present):
      Top: Live Unreal Engine / AirSim Drone Camera POV synced to episode time
      Bottom: Live 3D Obstacle World built from 24-bin polar depth + Planned 3D Detour
              (amber) vs. Flown Truth 3D Path (emerald) + Walking Subject Path (magenta)
  - 3D-first mode (when `frames_ep0/` is absent, e.g. scored RL rollout):
      Full-bleed 3D Voxel World + top-right 24-ray Polar Clearance Radar inset
  - Strictly obeys Instagram Reels 1080x1920 safe zones (X: 72..936, Y: 278..1240)
    with zero text overlap and outputs H.264 yuv420p +faststart MP4 + optional 4:5 cover PNG.

Usage:
  python3 tools/render_sim_3d_reel.py \
      --ep-dir /tmp/p4_s540 \
      --out ~/ig-clips/p4_s540_3d_training_reel.mp4 \
      --cover-out ~/ig-clips/p4_s540_3d_training_cover.png \
      --hook "AI Drone Learning 3D Obstacle Avoidance"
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
SAFE_W = SAFE_X1 - SAFE_X0  # 864 px

BC_BINS = 24
BC_RCAP = 3.0
VOXEL_RES = 0.25  # matches RollingVoxelMap.kt 0.25m resolution


def find_ffmpeg() -> str:
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    cands = sorted(
        glob.glob(str(Path.home() / ".venvs/*/lib/python*/site-packages/imageio_ffmpeg/binaries/ffmpeg-*"))
    )
    if cands:
        return cands[-1]
    raise RuntimeError("ffmpeg binary not found")


def load_font(size: int, mono: bool = False) -> ImageFont.FreeTypeFont:
    cands = (
        [
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
        ]
        if mono
        else [
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
        ]
    )
    for p in cands:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def load_episode(ep_dir: Path):
    ep_path = ep_dir / "ep0.json"
    npz_path = ep_dir / "bc_ep0.npz"
    if not ep_path.exists():
        raise FileNotFoundError(f"Missing {ep_path}")
    ep = json.loads(ep_path.read_text(encoding="utf-8"))
    cols = ep["log_cols"]
    ci = {c: i for i, c in enumerate(cols)}
    rows = []
    for r in ep["log"]:
        rows.append(
            {
                "t": float(r[ci["t"]]),
                "x": float(r[ci["x"]]),
                "y": float(r[ci["y"]]),
                "z": max(0.0, float(r[ci["z"]])),
                "yaw": float(r[ci["yaw"]]),
                "cvx": float(r[ci["cvx"]]),
                "cvy": float(r[ci["cvy"]]),
                "wx": float(r[ci["wx"]]),
                "wy": float(r[ci["wy"]]),
                "range_m": float(r[ci["range_m"]]),
                "yaw_rate": float(r[ci["yaw_rate"]]),
                "speed": float(r[ci["speed"]]),
                "vx_cmd": float(r[ci["vx_cmd"]]),
                "gimbal": float(r[ci["gimbal_pitch_deg"]]),
                "state": str(r[ci["state"]]),
            }
        )

    obs = act = shield = None
    if npz_path.exists():
        npz = np.load(npz_path)
        obs = npz["obs"].astype(np.float32)
        act = npz["act"].astype(np.float32)
        shield = npz["shield"].astype(np.float32) if "shield" in npz.files else np.zeros(len(rows), dtype=np.float32)

    frames_dir = ep_dir / "frames_ep0"
    frame_files = sorted(frames_dir.glob("f*.jpg")) if frames_dir.exists() else []
    summary = {}
    sp = ep_dir / "summary.json"
    if sp.exists():
        try:
            summary = json.loads(sp.read_text(encoding="utf-8"))
        except Exception:
            pass
    return ep, rows, obs, act, shield, frame_files, summary


def build_voxel_timeline(rows, obs):
    """Accumulate 0.25m 3D obstacle voxels from 24-bin polar proximity over time.
    Returns list of dicts (snapshot per tick): {(gx, gy): (hits, z_top, min_d)}.
    """
    timeline = []
    voxels: dict[tuple[int, int], list] = {}
    if obs is None:
        return [{} for _ in rows]

    n = min(len(rows), len(obs))
    for i in range(n):
        r = rows[i]
        prox = obs[i, :BC_BINS]
        x, y, z, yaw = r["x"], r["y"], r["z"], r["yaw"]
        for bi in range(BC_BINS):
            p = float(prox[bi])
            if p <= 0.05:
                continue
            d = BC_RCAP * (1.0 - p)
            if d < 0.25 or d >= BC_RCAP - 0.08:
                continue
            rel = bi * (2.0 * math.pi / BC_BINS)
            if rel >= math.pi:
                rel -= 2.0 * math.pi
            ang = yaw + rel
            ox = x + d * math.cos(ang)
            oy = y + d * math.sin(ang)
            # Exclude hits directly on top of the walking subject
            if math.hypot(ox - r["wx"], oy - r["wy"]) < 0.65:
                continue
            gx = int(round(ox / VOXEL_RES))
            gy = int(round(oy / VOXEL_RES))
            cur = voxels.get((gx, gy))
            if cur is None:
                voxels[(gx, gy)] = [1, max(1.8, z + 0.5), d]
            else:
                cur[0] = min(20, cur[0] + 1)
                cur[1] = max(cur[1], z + 0.5)
                cur[2] = min(cur[2], d)
        timeline.append({k: tuple(v) for k, v in voxels.items()})
    while len(timeline) < len(rows):
        timeline.append(timeline[-1] if timeline else {})
    return timeline


def project_3d(pts_xyz: np.ndarray, cam_pos: np.ndarray, cam_target: np.ndarray, cx: float, cy: float, fx: float):
    fwd = cam_target - cam_pos
    fwd /= max(1e-6, float(np.linalg.norm(fwd)))
    up_w = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    right = np.cross(fwd, up_w)
    rn = float(np.linalg.norm(right))
    right = right / rn if rn > 1e-6 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
    up = np.cross(right, fwd)

    rel = pts_xyz - cam_pos[None, :]
    z_c = rel @ fwd
    x_c = rel @ right
    y_c = rel @ up

    valid = z_c > 0.35
    u = cx + fx * (x_c / np.where(valid, z_c, 1.0))
    v = cy - fx * (y_c / np.where(valid, z_c, 1.0))
    return u, v, z_c, valid


def draw_voxel_column(canvas: np.ndarray, gx: int, gy: int, hits: int, z_top: float, min_d: float,
                      cam_pos, cam_target, cx, cy, fx, clip_y0: int, clip_y1: int):
    wx = gx * VOXEL_RES
    wy = gy * VOXEL_RES
    h = min(3.0, max(1.4, z_top))
    pts = np.array([[wx, wy, 0.0], [wx, wy, h]], dtype=np.float32)
    u, v, zc, val = project_3d(pts, cam_pos, cam_target, cx, cy, fx)
    if not (val[0] and val[1]):
        return
    u0, v0 = int(u[0]), int(v[0])
    u1, v1 = int(u[1]), int(v[1])
    if max(v0, v1) < clip_y0 or min(v0, v1) > clip_y1:
        return
    if u0 < -40 or u0 > W + 40:
        return

    # Color by proximity / confidence: close = hot orange/coral, mid = amber, far = cyan-teal
    if min_d < 1.2:
        col = (75, 110, 255)   # coral-red-orange BGR
    elif min_d < 2.0:
        col = (55, 195, 255)   # amber BGR
    else:
        col = (210, 195, 70)   # teal-cyan BGR

    w_px = max(3, min(14, int(115.0 / max(1.5, float(zc[0])))))
    # Translucent vertical pillar + glowing top cap
    cv2.line(canvas, (u0, v0), (u1, v1), (col[0] // 2, col[1] // 2, col[2] // 2), max(2, w_px), cv2.LINE_AA)
    cv2.rectangle(canvas, (u1 - w_px // 2, v1 - 3), (u1 + w_px // 2, v1 + 3), col, -1)
    if hits >= 2:
        cv2.circle(canvas, (u1, v1), max(2, w_px // 2), (255, 255, 255), 1, cv2.LINE_AA)


def draw_radar_inset(canvas: np.ndarray, r: dict, prox: np.ndarray | None,
                     act_i: np.ndarray | None, vx_dict: dict, x0: int, y0: int, size: int):
    # Dark frosted card
    overlay = canvas.copy()
    cv2.rectangle(overlay, (x0, y0), (x0 + size, y0 + size), (18, 24, 38), -1)
    cv2.addWeighted(overlay, 0.82, canvas, 0.18, 0.0, canvas)
    cv2.rectangle(canvas, (x0, y0), (x0 + size, y0 + size), (70, 95, 130), 2)

    cx = x0 + size // 2
    cy = y0 + size // 2 + 8
    rad_max = size // 2 - 22
    scale = rad_max / 3.5  # 3.5m radius

    # Range rings (1m, 2m, 3m)
    for rm in (1.0, 2.0, 3.0):
        cv2.circle(canvas, (cx, cy), int(rm * scale), (45, 62, 85), 1, cv2.LINE_AA)

    yaw = r["yaw"]
    # Draw 24 polar rays in body-up frame (nose = UP on radar)
    if prox is not None:
        for bi in range(BC_BINS):
            p = float(prox[bi])
            d = BC_RCAP * (1.0 - p)
            rel = bi * (2.0 * math.pi / BC_BINS)
            if rel >= math.pi:
                rel -= 2.0 * math.pi
            # Body-up: forward = -Y on screen, right = +X on screen
            # Note: in AirSim NED-like yaw, rel > 0 is clockwise (right)
            sx = cx + int(d * scale * math.sin(rel))
            sy = cy - int(d * scale * math.cos(rel))
            if p > 0.05:
                col = (75, 110, 255) if d < 1.2 else (55, 195, 255)
                cv2.line(canvas, (cx, cy), (sx, sy), col, 2, cv2.LINE_AA)
                cv2.circle(canvas, (sx, sy), 3, col, -1, cv2.LINE_AA)
            else:
                cv2.line(canvas, (cx, cy), (sx, sy), (40, 75, 65), 1, cv2.LINE_AA)

    # Walker relative position on radar
    dx = r["wx"] - r["x"]
    dy = r["wy"] - r["y"]
    c, s = math.cos(yaw), math.sin(yaw)
    fwd_w = dx * c + dy * s
    right_w = -dx * s + dy * c
    wx_px = cx + int(np.clip(right_w, -3.3, 3.3) * scale)
    wy_px = cy - int(np.clip(fwd_w, -3.3, 3.3) * scale)
    cv2.circle(canvas, (wx_px, wy_px), 6, (235, 95, 245), -1, cv2.LINE_AA)
    cv2.circle(canvas, (wx_px, wy_px), 8, (255, 255, 255), 1, cv2.LINE_AA)

    # Planned velocity vector (amber)
    if act_i is not None:
        px = cx + int(act_i[1] * 1.8 * scale)
        py = cy - int(act_i[0] * 1.8 * scale)
        cv2.arrowedLine(canvas, (cx, cy), (px, py), (45, 200, 255), 3, cv2.LINE_AA, tipLength=0.35)

    # Drone icon at center
    tri = np.array([[cx, cy - 8], [cx - 6, cy + 6], [cx + 6, cy + 6]], np.int32)
    cv2.fillPoly(canvas, [tri], (90, 245, 165))


def render_frame(
    idx: int,
    rows: list[dict],
    obs: np.ndarray | None,
    act: np.ndarray | None,
    shield: np.ndarray | None,
    voxels_tl: list[dict],
    frame_files: list[Path],
    ep_dur: float,
    hook: str,
    seed: int,
    f_hook,
    f_sub,
    f_mono,
    f_small,
) -> np.ndarray:
    has_pov = len(frame_files) > 0
    r = rows[idx]
    t = r["t"]
    prox = obs[idx, :BC_BINS] if obs is not None and idx < len(obs) else None
    act_i = act[idx] if act is not None and idx < len(act) else None
    sh_i = float(shield[idx]) if shield is not None and idx < len(shield) else 0.0

    # Deep slate gradient background
    canvas = np.zeros((H, W, 3), dtype=np.uint8)
    grad = np.linspace(14, 6, H, dtype=np.uint8)[:, None]
    canvas[:, :, 0] = np.clip(grad.astype(np.int32) + 12, 0, 255).astype(np.uint8)
    canvas[:, :, 1] = np.clip(grad.astype(np.int32) + 5, 0, 255).astype(np.uint8)
    canvas[:, :, 2] = grad

    # 3D viewport geometry
    if has_pov:
        pov_x0, pov_y0, pov_w, pov_h = SAFE_X0, 354, SAFE_W, 404  # cinema 2.14:1 inside safe zone
        v3_y0, v3_y1 = 768, 1520
        cx, cy, fx = W * 0.47, 975.0, 760.0
    else:
        v3_y0, v3_y1 = 350, 1560
        cx, cy, fx = W * 0.46, 820.0, 920.0

    # Smooth orbiting chase camera centered between drone & walker
    mid_x = 0.65 * r["x"] + 0.35 * r["wx"]
    mid_y = 0.65 * r["y"] + 0.35 * r["wy"]
    cam_ang = math.radians(-130.0) + 0.12 * math.sin(t * 0.25)
    cam_dist = 11.5
    cam_pos = np.array(
        [mid_x + cam_dist * math.cos(cam_ang), mid_y + cam_dist * math.sin(cam_ang), 7.6],
        dtype=np.float32,
    )
    cam_target = np.array([mid_x, mid_y, 1.1], dtype=np.float32)

    # 1) Ground 1m tactical grid around center
    gx0 = int(math.floor(mid_x)) - 10
    gy0 = int(math.floor(mid_y)) - 10
    for g in range(21):
        xg = float(gx0 + g)
        yg = float(gy0 + g)
        p1 = np.array([[xg, float(gy0), 0.0], [xg, float(gy0 + 20), 0.0]], dtype=np.float32)
        u, v, _, val = project_3d(p1, cam_pos, cam_target, cx, cy, fx)
        if val[0] and val[1]:
            cv2.line(canvas, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (26, 36, 52), 1, cv2.LINE_AA)
        p2 = np.array([[float(gx0), yg, 0.0], [float(gx0 + 20), yg, 0.0]], dtype=np.float32)
        u, v, _, val = project_3d(p2, cam_pos, cam_target, cx, cy, fx)
        if val[0] and val[1]:
            cv2.line(canvas, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (26, 36, 52), 1, cv2.LINE_AA)

    # 2) Accumulated 3D obstacle voxels (painter's order far -> near)
    vox = voxels_tl[idx]
    if vox:
        items = []
        for (gx, gy), (hits, z_top, min_d) in vox.items():
            dx = gx * VOXEL_RES - float(cam_pos[0])
            dy = gy * VOXEL_RES - float(cam_pos[1])
            items.append((dx * dx + dy * dy, gx, gy, hits, z_top, min_d))
        items.sort(reverse=True)
        for _, gx, gy, hits, z_top, min_d in items:
            draw_voxel_column(canvas, gx, gy, hits, z_top, min_d, cam_pos, cam_target, cx, cy, fx, v3_y0, v3_y1)

    # 3) Walker 3D path (magenta ribbon) + standing human beacon
    w_pts = np.array([[rows[k]["wx"], rows[k]["wy"], 0.05] for k in range(idx + 1)], dtype=np.float32)
    wu, wv, _, wval = project_3d(w_pts, cam_pos, cam_target, cx, cy, fx)
    for k in range(1, len(w_pts)):
        if wval[k - 1] and wval[k]:
            cv2.line(canvas, (int(wu[k - 1]), int(wv[k - 1])), (int(wu[k]), int(wv[k])), (180, 75, 210), 3, cv2.LINE_AA)
    # Human vertical figure (1.7m tall)
    hum = np.array([[r["wx"], r["wy"], 0.0], [r["wx"], r["wy"], 1.7]], dtype=np.float32)
    hu, hv, _, hval = project_3d(hum, cam_pos, cam_target, cx, cy, fx)
    if hval[0] and hval[1]:
        cv2.line(canvas, (int(hu[0]), int(hv[0])), (int(hu[1]), int(hv[1])), (235, 110, 255), 5, cv2.LINE_AA)
        cv2.circle(canvas, (int(hu[1]), int(hv[1])), 8, (255, 220, 255), -1, cv2.LINE_AA)

    # 4) Drone Truth 3D path (ground shadow + glowing emerald ribbon)
    d_pts = np.array([[rows[k]["x"], rows[k]["y"], rows[k]["z"]] for k in range(idx + 1)], dtype=np.float32)
    g_pts = d_pts.copy()
    g_pts[:, 2] = 0.02
    gu, gv, _, gval = project_3d(g_pts, cam_pos, cam_target, cx, cy, fx)
    du, dv, _, dval = project_3d(d_pts, cam_pos, cam_target, cx, cy, fx)
    for k in range(1, len(d_pts)):
        if gval[k - 1] and gval[k]:
            cv2.line(canvas, (int(gu[k - 1]), int(gv[k - 1])), (int(gu[k]), int(gv[k])), (35, 85, 65), 2, cv2.LINE_AA)
        if dval[k - 1] and dval[k]:
            cv2.line(canvas, (int(du[k - 1]), int(dv[k - 1])), (int(du[k]), int(dv[k])), (70, 240, 155), 4, cv2.LINE_AA)

    # 5) Live Planned Detour Arc (amber, 2.5s rollout of policy [vx, vy, yaw_rate])
    if act_i is not None:
        vx_p, vy_p, yr_p = float(act_i[0]), float(act_i[1]), float(act_i[2])
        px, py, pz, pyaw = r["x"], r["y"], r["z"], r["yaw"]
        plan_pts = [[px, py, pz]]
        for _ in range(10):
            dt_s = 0.25
            c_y, s_y = math.cos(pyaw), math.sin(pyaw)
            px += (vx_p * c_y - vy_p * s_y) * dt_s
            py += (vx_p * s_y + vy_p * c_y) * dt_s
            pyaw += yr_p * dt_s
            plan_pts.append([px, py, pz])
        plan_arr = np.array(plan_pts, dtype=np.float32)
        pu, pv, _, pval = project_3d(plan_arr, cam_pos, cam_target, cx, cy, fx)
        for k in range(1, len(plan_arr)):
            if pval[k - 1] and pval[k]:
                cv2.line(canvas, (int(pu[k - 1]), int(pv[k - 1])), (int(pu[k]), int(pv[k])), (45, 200, 255), 4, cv2.LINE_AA)
        if pval[-1]:
            cv2.circle(canvas, (int(pu[-1]), int(pv[-1])), 5, (45, 200, 255), -1, cv2.LINE_AA)

    # 6) Actual executed velocity vector (cyan) + Drone beacon + drop line
    if dval[-1] and gval[-1]:
        cv2.line(canvas, (int(gu[-1]), int(gv[-1])), (int(du[-1]), int(dv[-1])), (100, 210, 180), 1, cv2.LINE_AA)
        v_end = np.array(
            [[r["x"], r["y"], r["z"]], [r["x"] + r["cvx"] * 2.0, r["y"] + r["cvy"] * 2.0, r["z"]]],
            dtype=np.float32,
        )
        vu, vv, _, vval = project_3d(v_end, cam_pos, cam_target, cx, cy, fx)
        if vval[0] and vval[1]:
            cv2.arrowedLine(
                canvas, (int(vu[0]), int(vv[0])), (int(vu[1]), int(vv[1])), (255, 220, 60), 3, cv2.LINE_AA, tipLength=0.3
            )
        cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 9, (90, 255, 175), -1, cv2.LINE_AA)
        cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 12, (255, 255, 255), 2, cv2.LINE_AA)

    # 7) Top panel: Unreal Camera POV (if recorded) OR 24-ray Polar Radar inset
    if has_pov:
        fi = min(len(frame_files) - 1, int(round((t / max(0.01, ep_dur)) * (len(frame_files) - 1))))
        pov = cv2.imread(str(frame_files[fi]))
        if pov is not None:
            # Center-crop to match pov_w x pov_h aspect ratio cleanly
            ph, pw = pov.shape[:2]
            target_ar = pov_w / pov_h
            cur_ar = pw / ph
            if cur_ar < target_ar:
                nh = int(pw / target_ar)
                y_off = max(0, (ph - nh) // 2)
                pov = pov[y_off : y_off + nh, :]
            else:
                nw = int(ph * target_ar)
                x_off = max(0, (pw - nw) // 2)
                pov = pov[:, x_off : x_off + nw]
            pov_rs = cv2.resize(pov, (pov_w, pov_h), interpolation=cv2.INTER_AREA)
            canvas[pov_y0 : pov_y0 + pov_h, pov_x0 : pov_x0 + pov_w] = pov_rs
            cv2.rectangle(canvas, (pov_x0, pov_y0), (pov_x0 + pov_w, pov_y0 + pov_h), (85, 145, 210), 2)
    else:
        draw_radar_inset(canvas, r, prox, act_i, vox, SAFE_X1 - 224, 360, 224)

    # 8) Clean PIL HUD strictly inside Instagram safe zones (X: 72..936, Y: 278..1240)
    pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil, "RGBA")

    # Top header banner (Y: 278..346)
    draw.rounded_rectangle([SAFE_X0, 278, SAFE_X1, 344], radius=14, fill=(14, 20, 32, 220), outline=(70, 105, 150, 180), width=2)
    draw.text((SAFE_X0 + 18, 286), hook, font=f_hook, fill=(245, 250, 255, 255))
    sub_txt = f"PHASE 4 PPO  |  SEED {seed}  |  {r['state']}  |  T+{t:04.1f}s"
    draw.text((SAFE_X0 + 18, 321), sub_txt, font=f_small, fill=(130, 215, 255, 255))

    if has_pov:
        # Subtle badge on POV card
        draw.rounded_rectangle([SAFE_X0 + 12, 366, SAFE_X0 + 332, 396], radius=8, fill=(10, 16, 26, 205))
        draw.text((SAFE_X0 + 22, 372), f"UNREAL CAM POV  |  GIMBAL {r['gimbal']:+.0f}°", font=f_small, fill=(120, 245, 185, 255))
        # Subtle label on 3D view
        draw.rounded_rectangle([SAFE_X0 + 12, 778, SAFE_X0 + 325, 808], radius=8, fill=(10, 16, 26, 205))
        draw.text((SAFE_X0 + 22, 784), f"LIVE 3D VOXEL MAP  |  {len(vox)} CELLS", font=f_small, fill=(255, 205, 95, 255))
    else:
        draw.text((SAFE_X1 - 210, 366), "24-RAY POLAR RADAR", font=f_small, fill=(160, 210, 245, 255))

    # Bottom safe-zone telemetry + legend bar (Y: 1146..1238, strictly <= 1240!)
    draw.rounded_rectangle([SAFE_X0, 1146, SAFE_X1, 1238], radius=14, fill=(14, 20, 32, 225), outline=(70, 105, 150, 180), width=2)
    vy_val = float(act_i[1]) if act_i is not None else 0.0
    vx_val = float(act_i[0]) if act_i is not None else r["vx_cmd"]
    sh_tag = "SHIELD!" if sh_i > 0.5 else "CLEAR"
    sh_col = (255, 120, 100, 255) if sh_i > 0.5 else (110, 245, 175, 255)

    draw.text((SAFE_X0 + 18, 1156), f"ALT {r['z']:.1f}m   RNG {r['range_m']:.1f}m   PLAN vx:{vx_val:+.2f} vy:{vy_val:+.2f}", font=f_mono, fill=(235, 245, 255, 255))
    draw.text((SAFE_X1 - 125, 1156), sh_tag, font=f_mono, fill=sh_col)

    # Legend row (Y: 1196)
    ly = 1200
    items_leg = [
        ((70, 240, 155, 255), "TRUTH PATH"),
        ((255, 200, 45, 255), "PLANNED ARC"),
        ((235, 110, 255, 255), "WALKER"),
        ((255, 130, 80, 255), f"3D OBSTACLES ({len(vox)})"),
    ]
    lx = SAFE_X0 + 18
    for col_rgba, lbl in items_leg:
        draw.ellipse([lx, ly + 3, lx + 12, ly + 15], fill=col_rgba)
        draw.text((lx + 18, ly), lbl, font=f_small, fill=(215, 228, 242, 255))
        lx += 18 + len(lbl) * 10 + 22

    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


def main():
    ap = argparse.ArgumentParser(description="Render 9:16 AirSim 3D Training Reel (Instagram Reels safe zones)")
    ap.add_argument("--ep-dir", type=Path, required=True, help="Directory with ep0.json, bc_ep0.npz, optional frames_ep0/")
    ap.add_argument("--out", type=Path, required=True, help="Output 1080x1920 MP4 path")
    ap.add_argument("--cover-out", type=Path, default=None, help="Optional 1080x1350 (4:5) cover PNG path")
    ap.add_argument("--hook", default="AI Drone Building a 3D World Live")
    ap.add_argument("--speed", type=float, default=3.0, help="Playback speedup (default 3x)")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--max-sec", type=float, default=16.0)
    args = ap.parse_args()

    ep, rows, obs, act, shield, frame_files, summary = load_episode(args.ep_dir)
    if len(rows) < 5:
        raise RuntimeError(f"Too few ticks in {args.ep_dir}/ep0.json")

    seed = int(ep.get("seed", 0))
    t_end = rows[-1]["t"]
    voxels_tl = build_voxel_timeline(rows, obs)

    vid_dur = min(args.max_sec, max(4.0, t_end / max(0.5, args.speed)))
    n_frames = int(round(vid_dur * args.fps))

    f_hook = load_font(28, mono=False)
    f_sub = load_font(22, mono=False)
    f_mono = load_font(21, mono=True)
    f_small = load_font(16, mono=True)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = find_ffmpeg()
    cmd = [
        ffmpeg, "-y",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(args.fps),
        "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "20",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(args.out),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    assert proc.stdin is not None

    cover_frame = None
    cover_idx = int(n_frames * 0.62)

    for fi in range(n_frames):
        sim_t = (fi / max(1, n_frames - 1)) * t_end
        idx = min(len(rows) - 1, int(round((sim_t / max(0.01, t_end)) * (len(rows) - 1))))
        frame = render_frame(
            idx, rows, obs, act, shield, voxels_tl, frame_files, t_end,
            args.hook, seed, f_hook, f_sub, f_mono, f_small
        )
        proc.stdin.write(frame.tobytes())
        if fi == cover_idx:
            cover_frame = frame.copy()

    proc.stdin.close()
    err = proc.stderr.read() if proc.stderr else b""
    proc.wait()
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg failed: {err.decode('utf-8', errors='replace')[-500:]}")

    if args.cover_out and cover_frame is not None:
        args.cover_out.parent.mkdir(parents=True, exist_ok=True)
        # 4:5 (1080x1350) crop centered on safe zone Y: 225..1575
        crop = cover_frame[225:1575, 0:W]
        cv2.imwrite(str(args.cover_out), crop)

    mode_str = f"SPLIT-SCREEN POV ({len(frame_files)} frames)" if frame_files else "3D + 24-RAY RADAR"
    print(f"OK [{mode_str}] -> {args.out} ({n_frames} frames, {vid_dur:.1f}s @ {args.fps}fps, {len(voxels_tl[-1])} voxels)")


if __name__ == "__main__":
    main()
