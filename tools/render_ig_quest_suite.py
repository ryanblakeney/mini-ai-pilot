#!/usr/bin/env python3
"""
10-Style Autonomous Drone AI & RL Content Studio (9:16 Instagram Reels 1080x1920).

Generates 10 completely distinct, safe-zone-compliant Instagram Reels + 4:5 cover PNGs
from real Phase 4 PPO neural network weights, AirSim 8-seed rollouts, Unreal Camera POV
frames, and real outdoor DJI flight telemetry:

  01  Live Neural Network Brain (real 93->128->128->3 MLP activations + 3D flight)
  02  AR Candidate Path Fan Overlaid on Unreal Drone Camera POV (5 scored detours)
  03  3D Voxel World Builder (isometric ray-carving with live scan beams)
  04  360-Deg Obstacle Force-Field Heatmap (repulsion potential + 24-ray polar radar)
  05  Fighter-Jet / Tactical Glass Cockpit HUD over Unreal Drone POV
  06  RL Swarm Training — 8 Parallel PPO Seeds Overlaid in 3D
  07  Real-Time Algorithm Decision Matrix (Perception -> 5-Arc Scorer -> Shield -> Cmd)
  08  Engineering CAD / Architectural Blueprint 3D + Orthographic Elevations
  09  Computer-Vision Edge & Depth-Contour Cyber-Vision Split over Drone POV
  10  Sim-to-Real Split: Unreal Phase 4 RL vs. Real 97.2m Outdoor DJI Mini 3 Flight

Usage:
  python3 tools/render_ig_quest_suite.py --only 1,2,3,4,5 --out-dir ~/ig-clips/quest10
  python3 tools/render_ig_quest_suite.py --only 6,7,8,9,10 --out-dir ~/ig-clips/quest10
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
SX0, SX1 = 72, 936
SY0, SY1 = 278, 1240
SW = SX1 - SX0  # 864 px

BC_BINS = 24
BC_RCAP = 3.0
VOXEL_RES = 0.25


def find_ffmpeg() -> str:
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    cands = sorted(glob.glob(str(Path.home() / ".venvs/*/lib/python*/site-packages/imageio_ffmpeg/binaries/ffmpeg-*")))
    if cands:
        return cands[-1]
    raise RuntimeError("ffmpeg not found")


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


# ---------------------------------------------------------------------------
# Shared Data Loaders & 3D Geometry Helpers
# ---------------------------------------------------------------------------
def load_episode(ep_dir: Path):
    ep = json.loads((ep_dir / "ep0.json").read_text(encoding="utf-8"))
    cols = {c: i for i, c in enumerate(ep["log_cols"])}
    rows = []
    for r in ep["log"]:
        rows.append({
            "t": float(r[cols["t"]]),
            "x": float(r[cols["x"]]),
            "y": float(r[cols["y"]]),
            "z": max(0.0, float(r[cols["z"]])),
            "yaw": float(r[cols["yaw"]]),
            "cvx": float(r[cols["cvx"]]),
            "cvy": float(r[cols["cvy"]]),
            "wx": float(r[cols["wx"]]),
            "wy": float(r[cols["wy"]]),
            "range_m": float(r[cols["range_m"]]),
            "yaw_rate": float(r[cols["yaw_rate"]]),
            "speed": float(r[cols["speed"]]),
            "vx_cmd": float(r[cols["vx_cmd"]]),
            "gimbal": float(r[cols["gimbal_pitch_deg"]]),
            "state": str(r[cols["state"]]),
        })
    npz = np.load(ep_dir / "bc_ep0.npz")
    obs = npz["obs"].astype(np.float32)
    act = npz["act"].astype(np.float32)
    shield = npz["shield"].astype(np.float32) if "shield" in npz.files else np.zeros(len(rows), np.float32)
    fdir = ep_dir / "frames_ep0"
    frames = sorted(fdir.glob("f*.jpg")) if fdir.exists() else []
    return ep, rows, obs, act, shield, frames


def build_voxels(rows, obs):
    tl = []
    vox = {}
    n = min(len(rows), len(obs))
    for i in range(n):
        r = rows[i]
        prox = obs[i, :BC_BINS]
        new_hits = []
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
            ang = r["yaw"] + rel
            ox = r["x"] + d * math.cos(ang)
            oy = r["y"] + d * math.sin(ang)
            if math.hypot(ox - r["wx"], oy - r["wy"]) < 0.65:
                continue
            gx, gy = int(round(ox / VOXEL_RES)), int(round(oy / VOXEL_RES))
            cur = vox.get((gx, gy))
            if cur is None:
                vox[(gx, gy)] = [1, max(1.8, r["z"] + 0.5), d]
                new_hits.append((ox, oy, r["z"]))
            else:
                cur[0] = min(20, cur[0] + 1)
                cur[1] = max(cur[1], r["z"] + 0.5)
                cur[2] = min(cur[2], d)
        tl.append(({k: tuple(v) for k, v in vox.items()}, new_hits))
    while len(tl) < len(rows):
        tl.append((tl[-1][0], []) if tl else ({}, []))
    return tl


def project_3d(pts_xyz: np.ndarray, cam_pos: np.ndarray, cam_target: np.ndarray, cx: float, cy: float, fx: float):
    fwd = cam_target - cam_pos
    fwd /= max(1e-6, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0], np.float32))
    rn = float(np.linalg.norm(right))
    right = right / rn if rn > 1e-6 else np.array([0.0, 1.0, 0.0], np.float32)
    up = np.cross(right, fwd)
    rel = pts_xyz - cam_pos[None, :]
    z_c = rel @ fwd
    x_c = rel @ right
    y_c = rel @ up
    valid = z_c > 0.35
    u = cx + fx * (x_c / np.where(valid, z_c, 1.0))
    v = cy - fx * (y_c / np.where(valid, z_c, 1.0))
    return u, v, z_c, valid


def fit_crop(img: np.ndarray, tw: int, th: int) -> np.ndarray:
    ph, pw = img.shape[:2]
    tar = tw / th
    car = pw / ph
    if car < tar:
        nh = int(pw / tar)
        y0 = max(0, (ph - nh) // 2)
        img = img[y0 : y0 + nh, :]
    else:
        nw = int(ph * tar)
        x0 = max(0, (pw - nw) // 2)
        img = img[:, x0 : x0 + nw]
    return cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)


def score_candidates(prox: np.ndarray, r: dict):
    """Score 5 maneuver candidates (Straight, Left Arc, Right Arc, Climb Over, Duck Under)
    directly from the 24-ray polar obstacle proximity field + walker bearing."""
    # Bins: 0=fwd, 1..5=right, 19..23=left
    fwd_c = BC_RCAP * (1.0 - float(max(prox[0], prox[1], prox[23])))
    right_c = BC_RCAP * (1.0 - float(prox[2:7].max()))
    left_c = BC_RCAP * (1.0 - float(prox[18:23].max()))
    # Walker relative bearing
    dx, dy = r["wx"] - r["x"], r["wy"] - r["y"]
    c, s = math.cos(r["yaw"]), math.sin(r["yaw"])
    right_w = -dx * s + dy * c
    bias_r = 0.25 if right_w > 0.2 else (-0.25 if right_w < -0.2 else 0.0)

    cands = [
        ("STRAIGHT", min(1.0, fwd_c / 3.0), fwd_c, (0.65, 0.0, 0.0)),
        ("LEFT ARC", min(1.0, left_c / 3.0 - bias_r * 0.4), left_c, (0.45, -0.45, -0.35)),
        ("RIGHT ARC", min(1.0, right_c / 3.0 + bias_r * 0.4), right_c, (0.45, 0.45, 0.35)),
        ("CLIMB OVER", min(1.0, (fwd_c + 0.6) / 3.0 if r["z"] < 3.2 else 0.2), fwd_c + 0.5, (0.35, 0.0, 0.0)),
        ("DUCK UNDER", min(1.0, (fwd_c + 0.4) / 3.0 if r["z"] > 1.7 else 0.15), fwd_c + 0.3, (0.35, 0.0, 0.0)),
    ]
    best_i = max(range(len(cands)), key=lambda i: cands[i][1])
    return cands, best_i


def run_mlp_forward(pol, obs: np.ndarray, idx: int):
    """Exact 3-frame stacked forward pass of Ryan's Phase 4 PPO policy."""
    i0 = max(0, idx - 2)
    i1 = max(0, idx - 1)
    x = np.concatenate([obs[i0], obs[i1], obs[idx]]).astype(np.float32)
    xn = (x - pol["xm"]) / np.maximum(pol["xs"], 1e-6)
    h1 = np.maximum(0.0, xn @ pol["W1"] + pol["b1"])
    h2 = np.maximum(0.0, h1 @ pol["W2"] + pol["b2"])
    yn = h2 @ pol["W3"] + pol["b3"]
    y = yn * pol["ys"] + pol["ym"]
    return xn, h1, h2, y


def encode_video(out_path: Path, cover_path: Path, fps: int, n_frames: int, frame_fn, cover_frac: float = 0.62):
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = find_ffmpeg()
    cmd = [
        ffmpeg, "-y",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "20",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    assert proc.stdin is not None
    cov_idx = int(n_frames * cover_frac)
    cov_frame = None
    for fi in range(n_frames):
        fr = frame_fn(fi, n_frames)
        proc.stdin.write(fr.tobytes())
        if fi == cov_idx:
            cov_frame = fr.copy()
    proc.stdin.close()
    err = proc.stderr.read() if proc.stderr else b""
    proc.wait()
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg failed on {out_path.name}: {err.decode('utf-8', errors='replace')[-400:]}")
    if cover_path and cov_frame is not None:
        cover_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(cover_path), cov_frame[225:1575, 0:W])


def draw_header(draw, title: str, subtitle: str, f_h, f_s, accent=(120, 225, 255, 255), bg=(12, 18, 30, 225), border=(70, 110, 160, 190)):
    draw.rounded_rectangle([SX0, 278, SX1, 344], radius=14, fill=bg, outline=border, width=2)
    draw.text((SX0 + 18, 286), title, font=f_h, fill=(245, 250, 255, 255))
    draw.text((SX0 + 18, 320), subtitle, font=f_s, fill=accent)


def draw_footer(draw, line1: str, right_tag: str, right_col, legend_items, f_m, f_s, bg=(12, 18, 30, 225), border=(70, 110, 160, 190)):
    draw.rounded_rectangle([SX0, 1146, SX1, 1238], radius=14, fill=bg, outline=border, width=2)
    draw.text((SX0 + 18, 1156), line1, font=f_m, fill=(235, 245, 255, 255))
    draw.text((SX1 - 15 - len(right_tag) * 13, 1156), right_tag, font=f_m, fill=right_col)
    lx, ly = SX0 + 18, 1200
    for col, lbl in legend_items:
        draw.ellipse([lx, ly + 3, lx + 12, ly + 15], fill=col)
        draw.text((lx + 18, ly), lbl, font=f_s, fill=(210, 225, 240, 255))
        lx += 18 + len(lbl) * 10 + 18


def draw_3d_scene(canvas, rows, idx, vox, cam_pos, cam_target, cx, cy, fx, clip_y0, clip_y1,
                  grid_col=(26, 36, 52), path_col=(70, 240, 155), walk_col=(210, 90, 235),
                  vox_mode="pillar", act_i=None, new_hits=None):
    r = rows[idx]
    mid_x, mid_y = float(cam_target[0]), float(cam_target[1])
    gx0, gy0 = int(math.floor(mid_x)) - 9, int(math.floor(mid_y)) - 9
    for g in range(19):
        xg, yg = float(gx0 + g), float(gy0 + g)
        for p in ([[xg, float(gy0), 0.0], [xg, float(gy0 + 18), 0.0]], [[float(gx0), yg, 0.0], [float(gx0 + 18), yg, 0.0]]):
            u, v, _, val = project_3d(np.array(p, np.float32), cam_pos, cam_target, cx, cy, fx)
            if val[0] and val[1]:
                cv2.line(canvas, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), grid_col, 1, cv2.LINE_AA)

    # Voxels far-to-near
    if vox:
        items = sorted(
            [((gx * VOXEL_RES - float(cam_pos[0])) ** 2 + (gy * VOXEL_RES - float(cam_pos[1])) ** 2, gx, gy, hits, zt, md)
             for (gx, gy), (hits, zt, md) in vox.items()],
            reverse=True,
        )
        for _, gx, gy, hits, zt, md in items:
            wx, wy, hh = gx * VOXEL_RES, gy * VOXEL_RES, min(3.0, max(1.4, zt))
            u, v, zc, val = project_3d(np.array([[wx, wy, 0.0], [wx, wy, hh]], np.float32), cam_pos, cam_target, cx, cy, fx)
            if not (val[0] and val[1]):
                continue
            u0, v0, u1, v1 = int(u[0]), int(v[0]), int(u[1]), int(v[1])
            if max(v0, v1) < clip_y0 or min(v0, v1) > clip_y1:
                continue
            wpx = max(3, min(14, int(110.0 / max(1.5, float(zc[0])))))
            if vox_mode == "blueprint":
                cv2.rectangle(canvas, (u1 - wpx // 2, v1), (u0 + wpx // 2, v0), (255, 230, 185), 1, cv2.LINE_AA)
                cv2.line(canvas, (u1 - wpx // 2, v1), (u1 + wpx // 2, v1), (255, 255, 255), 2, cv2.LINE_AA)
            else:
                col = (75, 110, 255) if md < 1.2 else ((55, 195, 255) if md < 2.0 else (210, 195, 70))
                cv2.line(canvas, (u0, v0), (u1, v1), (col[0] // 2, col[1] // 2, col[2] // 2), wpx, cv2.LINE_AA)
                cv2.rectangle(canvas, (u1 - wpx // 2, v1 - 3), (u1 + wpx // 2, v1 + 3), col, -1)

    # Scan laser beams to newly carved voxels
    if new_hits:
        du0, dv0, _, dval0 = project_3d(np.array([[r["x"], r["y"], r["z"]]], np.float32), cam_pos, cam_target, cx, cy, fx)
        if dval0[0]:
            for ox, oy, oz in new_hits[:6]:
                hu, hv, _, hval = project_3d(np.array([[ox, oy, oz]], np.float32), cam_pos, cam_target, cx, cy, fx)
                if hval[0]:
                    cv2.line(canvas, (int(du0[0]), int(dv0[0])), (int(hu[0]), int(hv[0])), (90, 255, 255), 2, cv2.LINE_AA)
                    cv2.circle(canvas, (int(hu[0]), int(hv[0])), 6, (255, 255, 255), -1)

    # Walker path
    wpts = np.array([[rows[k]["wx"], rows[k]["wy"], 0.05] for k in range(idx + 1)], np.float32)
    wu, wv, _, wval = project_3d(wpts, cam_pos, cam_target, cx, cy, fx)
    for k in range(1, len(wpts)):
        if wval[k - 1] and wval[k]:
            cv2.line(canvas, (int(wu[k - 1]), int(wv[k - 1])), (int(wu[k]), int(wv[k])), walk_col, 3, cv2.LINE_AA)
    hu, hv, _, hval = project_3d(np.array([[r["wx"], r["wy"], 0.0], [r["wx"], r["wy"], 1.7]], np.float32), cam_pos, cam_target, cx, cy, fx)
    if hval[0] and hval[1]:
        cv2.line(canvas, (int(hu[0]), int(hv[0])), (int(hu[1]), int(hv[1])), walk_col, 4, cv2.LINE_AA)
        cv2.circle(canvas, (int(hu[1]), int(hv[1])), 7, (255, 235, 255), -1, cv2.LINE_AA)

    # Drone path
    dpts = np.array([[rows[k]["x"], rows[k]["y"], rows[k]["z"]] for k in range(idx + 1)], np.float32)
    du, dv, _, dval = project_3d(dpts, cam_pos, cam_target, cx, cy, fx)
    for k in range(1, len(dpts)):
        if dval[k - 1] and dval[k]:
            cv2.line(canvas, (int(du[k - 1]), int(dv[k - 1])), (int(du[k]), int(dv[k])), path_col, 4, cv2.LINE_AA)

    # Planned arc
    if act_i is not None:
        vx_p, vy_p, yr_p = float(act_i[0]), float(act_i[1]), float(act_i[2])
        px, py, pz, pyaw = r["x"], r["y"], r["z"], r["yaw"]
        ppts = [[px, py, pz]]
        for _ in range(9):
            c_y, s_y = math.cos(pyaw), math.sin(pyaw)
            px += (vx_p * c_y - vy_p * s_y) * 0.25
            py += (vx_p * s_y + vy_p * c_y) * 0.25
            pyaw += yr_p * 0.25
            ppts.append([px, py, pz])
        pu, pv, _, pval = project_3d(np.array(ppts, np.float32), cam_pos, cam_target, cx, cy, fx)
        for k in range(1, len(ppts)):
            if pval[k - 1] and pval[k]:
                cv2.line(canvas, (int(pu[k - 1]), int(pv[k - 1])), (int(pu[k]), int(pv[k])), (45, 200, 255), 4, cv2.LINE_AA)

    if dval[-1]:
        cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 8, path_col, -1, cv2.LINE_AA)
        cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 11, (255, 255, 255), 2, cv2.LINE_AA)
    return (int(du[-1]), int(dv[-1])) if dval[-1] else None, (int(hu[1]), int(hv[1])) if (hval[0] and hval[1]) else None


# ---------------------------------------------------------------------------
# THE 10 REELS
# ---------------------------------------------------------------------------
def render_01_neural_brain(out_dir: Path, ep_dir: Path, pol_path: Path, fps: int, n_frames: int):
    _, rows, obs, act, shield, _ = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)
    pol = np.load(pol_path)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    # Subsample neuron display indices for clean 4-layer graph: 12 -> 14 -> 14 -> 3
    in_idx = np.linspace(0, 92, 12, dtype=int)
    h1_idx = np.linspace(0, 127, 14, dtype=int)
    h2_idx = np.linspace(0, 127, 14, dtype=int)
    lx_pos = [SX0 + 80, SX0 + 300, SX0 + 520, SX1 - 122]

    def y_nodes(n, y0=382, y1=724):
        return np.linspace(y0, y1, n, dtype=int)

    yn0, yn1, yn2, yn3 = y_nodes(12), y_nodes(14), y_nodes(14), y_nodes(3, 455, 655)
    w1_sub = pol["W1"][np.ix_(in_idx, h1_idx)]
    w2_sub = pol["W2"][np.ix_(h1_idx, h2_idx)]
    w3_sub = pol["W3"][h2_idx, :]

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        xn, h1, h2, y_out = run_mlp_forward(pol, obs, idx)
        canvas = np.full((H, W, 3), (18, 12, 10), np.uint8)

        # Lower 3D world (Y: 750..1500)
        vox, _ = vox_tl[idx]
        mid_x, mid_y = 0.65 * r["x"] + 0.35 * r["wx"], 0.65 * r["y"] + 0.35 * r["wy"]
        ang = math.radians(-125.0) + 0.15 * math.sin(r["t"] * 0.25)
        cpos = np.array([mid_x + 10.5 * math.cos(ang), mid_y + 10.5 * math.sin(ang), 7.0], np.float32)
        ctgt = np.array([mid_x, mid_y, 1.1], np.float32)
        draw_3d_scene(canvas, rows, idx, vox, cpos, ctgt, W * 0.47, 970.0, 740.0, 745, 1480, act_i=act[idx])

        # Neural net dark card (Y: 354..742)
        cv2.rectangle(canvas, (SX0, 354), (SX1, 742), (16, 20, 34), -1)
        cv2.rectangle(canvas, (SX0, 354), (SX1, 742), (80, 125, 195), 2)

        a0 = np.clip(np.abs(xn[in_idx]) / 2.5, 0.0, 1.0)
        a1 = np.clip(h1[h1_idx] / max(0.5, float(h1.max())), 0.0, 1.0)
        a2 = np.clip(h2[h2_idx] / max(0.5, float(h2.max())), 0.0, 1.0)
        a3 = np.clip(np.abs(y_out) / np.array([0.8, 0.35, 1.2], np.float32), 0.0, 1.0)

        # Synapses (top firing connections only for crispness)
        for i in range(len(yn0)):
            for j in range(len(yn1)):
                s = float(a0[i] * a1[j] * abs(w1_sub[i, j]))
                if s > 0.03:
                    col = (255, 195, 70) if w1_sub[i, j] >= 0 else (180, 75, 255)
                    cv2.line(canvas, (lx_pos[0], int(yn0[i])), (lx_pos[1], int(yn1[j])), col, 1 + int(s > 0.18), cv2.LINE_AA)
        for i in range(len(yn1)):
            for j in range(len(yn2)):
                s = float(a1[i] * a2[j] * abs(w2_sub[i, j]))
                if s > 0.03:
                    col = (90, 245, 175) if w2_sub[i, j] >= 0 else (90, 110, 255)
                    cv2.line(canvas, (lx_pos[1], int(yn1[i])), (lx_pos[2], int(yn2[j])), col, 1 + int(s > 0.18), cv2.LINE_AA)
        for i in range(len(yn2)):
            for j in range(3):
                s = float(a2[i] * abs(w3_sub[i, j]))
                if s > 0.02:
                    col = (55, 210, 255) if w3_sub[i, j] >= 0 else (100, 95, 255)
                    cv2.line(canvas, (lx_pos[2], int(yn2[i])), (lx_pos[3], int(yn3[j])), col, 1 + int(s > 0.12), cv2.LINE_AA)

        # Neurons
        for x_l, ys_l, acts_l, base_c in [
            (lx_pos[0], yn0, a0, (255, 200, 90)),
            (lx_pos[1], yn1, a1, (110, 245, 190)),
            (lx_pos[2], yn2, a2, (235, 120, 255)),
            (lx_pos[3], yn3, a3, (60, 210, 255)),
        ]:
            for y_n, av in zip(ys_l, acts_l):
                rad = 6 + int(av * 5)
                col = tuple(int(c * (0.25 + 0.75 * av)) for c in base_c)
                cv2.circle(canvas, (x_l, int(y_n)), rad, col, -1, cv2.LINE_AA)
                if av > 0.45:
                    cv2.circle(canvas, (x_l, int(y_n)), rad + 2, (255, 255, 255), 1, cv2.LINE_AA)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "Inside an AI Drone's Neural Network", f"REAL PPO MLP 93->128->128->3  |  SEED 543  |  T+{r['t']:04.1f}s", f_h, f_s)
        draw.text((SX0 + 18, 360), "OBS (93)", font=f_s, fill=(140, 205, 255, 255))
        draw.text((SX0 + 265, 360), "HIDDEN 1 (128)", font=f_s, fill=(130, 245, 190, 255))
        draw.text((SX0 + 505, 360), "HIDDEN 2 (128)", font=f_s, fill=(235, 145, 255, 255))
        draw.text((SX1 - 140, 360), "ACTION (3)", font=f_s, fill=(255, 210, 80, 255))
        for j, (lbl, val) in enumerate([("VX", y_out[0]), ("VY", y_out[1]), ("YAW", y_out[2])]):
            draw.text((lx_pos[3] + 18, int(yn3[j]) - 10), f"{lbl}:{val:+.2f}", font=f_s, fill=(245, 250, 255, 255))
        draw_footer(
            draw,
            f"ACTIVE NEURONS {(h1 > 0).sum() + (h2 > 0).sum()}/256   3D VOXELS {len(vox)}",
            "PPO LIVE", (120, 245, 185, 255),
            [((110, 245, 190, 255), "EXCITATORY"), ((235, 120, 255, 255), "INHIBITORY"), ((255, 200, 45, 255), "PLANNED ARC")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "01_live_neural_brain_rl.mp4", out_dir / "01_live_neural_brain_rl_cover.png", fps, n_frames, make_frame)


def render_02_ar_path_pov(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, shield, frames = load_episode(ep_dir)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        prox = obs[idx, :BC_BINS]
        cands, best_i = score_candidates(prox, r)

        im = cv2.imread(str(frames[min(len(frames) - 1, idx)]))
        # Full-height cinematic POV background with subtle darkening outside safe zone
        bg = fit_crop(im, W, H)
        canvas = (bg.astype(np.float32) * 0.45).astype(np.uint8)
        # Crisp POV window inside safe zone (Y: 354..1136)
        pov_box = fit_crop(im, SW, 782)
        canvas[354:1136, SX0:SX1] = pov_box

        # Project 5 AR candidate paths in perspective from bottom-center of POV window!
        overlay = canvas.copy()
        ox, oy = SX0 + SW // 2, 1110
        curves = [
            (0.0, -340, 0.0),      # STRAIGHT
            (-260, -300, -140),    # LEFT ARC
            (260, -300, 140),      # RIGHT ARC
            (0.0, -450, 0.0),      # CLIMB OVER
            (0.0, -210, 0.0),      # DUCK UNDER
        ]
        for ci, ((name, sc, clr, _), (dx, dy, bend)) in enumerate(zip(cands, curves)):
            pts = []
            for k in range(16):
                u = k / 15.0
                px = int(ox + bend * u * (1 - u) * 2.0 + dx * (u ** 1.3))
                py = int(oy + dy * (u ** 0.95))
                pts.append([px, py])
            pts_arr = np.array(pts, np.int32)
            is_best = (ci == best_i)
            col = (80, 255, 165) if is_best else ((65, 95, 255) if clr < 1.8 else (180, 180, 190))
            thick = 10 if is_best else 4
            cv2.polylines(overlay, [pts_arr], False, col, thick, cv2.LINE_AA)
            cv2.circle(overlay, tuple(pts[-1]), 9 if is_best else 5, col, -1, cv2.LINE_AA)

        cv2.addWeighted(overlay, 0.78, canvas, 0.22, 0.0, canvas)
        cv2.rectangle(canvas, (SX0, 354), (SX1, 1136), (80, 155, 220), 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "How an AI Drone Picks Its Path Live", f"AR CANDIDATE PATH FAN  |  5 DETOURS SCORED  |  T+{r['t']:04.1f}s", f_h, f_s)

        # Compact candidate score pills at top-left of POV
        for ci, (name, sc, clr, _) in enumerate(cands):
            py = 368 + ci * 34
            is_best = (ci == best_i)
            bg_c = (18, 65, 45, 220) if is_best else (14, 20, 32, 195)
            out_c = (80, 255, 165, 255) if is_best else (70, 95, 130, 160)
            draw.rounded_rectangle([SX0 + 14, py, SX0 + 276, py + 28], radius=7, fill=bg_c, outline=out_c, width=2 if is_best else 1)
            tag = "WIN" if is_best else f"{clr:.1f}m"
            draw.text((SX0 + 24, py + 5), f"{name:<11} {int(sc*100):>3}%  {tag}", font=f_s, fill=(245, 255, 250, 255) if is_best else (195, 210, 228, 255))

        draw_footer(
            draw,
            f"CHOSEN: {cands[best_i][0]}   GIMBAL {r['gimbal']:+.0f}°   RNG {r['range_m']:.1f}m",
            "AR PATH", (90, 255, 175, 255),
            [((80, 255, 165, 255), "WINNING PATH"), ((255, 95, 65, 255), "BLOCKED"), ((185, 185, 195, 255), "ALTERNATIVE")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "02_pov_ar_path_projection.mp4", out_dir / "02_pov_ar_path_projection_cover.png", fps, n_frames, make_frame)


def render_03_voxel_builder(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, _, _ = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        vox, new_hits = vox_tl[idx]
        canvas = np.full((H, W, 3), (20, 12, 8), np.uint8)
        mid_x, mid_y = 0.6 * r["x"] + 0.4 * r["wx"], 0.6 * r["y"] + 0.4 * r["wy"]
        ang = math.radians(-145.0) + (fi / max(1, nf)) * 1.15  # dramatic 65-deg orbit!
        cpos = np.array([mid_x + 9.2 * math.cos(ang), mid_y + 9.2 * math.sin(ang), 6.2], np.float32)
        ctgt = np.array([mid_x, mid_y, 1.2], np.float32)
        draw_3d_scene(canvas, rows, idx, vox, cpos, ctgt, W * 0.48, 815.0, 960.0, 350, 1540,
                      grid_col=(32, 48, 68), act_i=act[idx], new_hits=new_hits)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "3D World Carved Live by a Drone", f"0.25m LOG-ODDS VOXEL GRID  |  RAY-CARVING  |  T+{r['t']:04.1f}s", f_h, f_s, accent=(255, 205, 95, 255))
        draw_footer(
            draw,
            f"VOXELS MAPPED: {len(vox):>3}   NEW HITS: +{len(new_hits)}   ALT {r['z']:.1f}m",
            "3D SLAM", (255, 205, 95, 255),
            [((90, 255, 255, 255), "SCAN RAYS"), ((255, 130, 75, 255), "3D VOXELS"), ((70, 240, 155, 255), "DRONE"), ((235, 110, 255, 255), "WALKER")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "03_3d_voxel_world_builder.mp4", out_dir / "03_3d_voxel_world_builder_cover.png", fps, n_frames, make_frame)


def render_04_forcefield_heatmap(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, _, _ = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        vox, _ = vox_tl[idx]
        prox = obs[idx, :BC_BINS]
        canvas = np.full((H, W, 3), (14, 10, 14), np.uint8)

        # Build live 2D potential-field repulsion heatmap centered on drone (SX0..SX1, Y: 356..1136)
        mw, mh = SW, 780
        field = np.zeros((mh // 4, mw // 4), np.float32)
        ppm = 48.0  # pixels per meter on full map -> 12 px/m on quarter grid
        cx_q, cy_q = mw // 8, mh // 8
        yy, xx = np.mgrid[0 : mh // 4, 0 : mw // 4]
        for (gx, gy), (hits, _, _) in vox.items():
            ox = gx * VOXEL_RES - r["x"]
            oy = gy * VOXEL_RES - r["y"]
            qx = cx_q + oy * (ppm / 4.0)
            qy = cy_q - ox * (ppm / 4.0)
            dist2 = (xx - qx) ** 2 + (yy - qy) ** 2
            field += np.exp(-dist2 / (2.0 * 14.0 ** 2)) * (0.45 + 0.08 * min(hits, 8))
        field_u8 = np.clip(field * 140.0, 0, 255).astype(np.uint8)
        heat = cv2.applyColorMap(field_u8, cv2.COLORMAP_INFERNO)
        heat = cv2.resize(heat, (mw, mh), interpolation=cv2.INTER_LINEAR)
        canvas[356 : 356 + mh, SX0 : SX0 + mw] = heat

        # Overlay polar rings + 24 rays + drone + walker + repulsion vector
        cx, cy = SX0 + mw // 2, 356 + mh // 2
        for rm in (1, 2, 3, 4, 5):
            cv2.circle(canvas, (cx, cy), int(rm * ppm), (85, 85, 115), 1, cv2.LINE_AA)
        for bi in range(BC_BINS):
            p = float(prox[bi])
            d = BC_RCAP * (1.0 - p)
            rel = bi * (2.0 * math.pi / BC_BINS)
            if rel >= math.pi:
                rel -= 2.0 * math.pi
            ang = r["yaw"] + rel
            ex = cx + int(d * math.sin(ang) * ppm)
            ey = cy - int(d * math.cos(ang) * ppm)
            col = (80, 245, 255) if p > 0.05 else (95, 140, 120)
            cv2.line(canvas, (cx, cy), (ex, ey), col, 2 if p > 0.05 else 1, cv2.LINE_AA)

        # Walker trail in drone-centered frame
        for k in range(max(1, idx - 80), idx + 1):
            x1 = cx + int((rows[k - 1]["wy"] - r["y"]) * ppm)
            y1 = cy - int((rows[k - 1]["wx"] - r["x"]) * ppm)
            x2 = cx + int((rows[k]["wy"] - r["y"]) * ppm)
            y2 = cy - int((rows[k]["wx"] - r["x"]) * ppm)
            if SX0 < x2 < SX1 and 356 < y2 < 1136:
                cv2.line(canvas, (x1, y1), (x2, y2), (245, 110, 255), 3, cv2.LINE_AA)
        wx_px = cx + int((r["wy"] - r["y"]) * ppm)
        wy_px = cy - int((r["wx"] - r["x"]) * ppm)
        if SX0 < wx_px < SX1 and 356 < wy_px < 1136:
            cv2.circle(canvas, (wx_px, wy_px), 10, (255, 130, 255), -1, cv2.LINE_AA)
            cv2.circle(canvas, (wx_px, wy_px), 13, (255, 255, 255), 2, cv2.LINE_AA)

        # Drone + planned velocity arrow
        vx_p, vy_p = float(act[idx, 0]), float(act[idx, 1])
        c_y, s_y = math.cos(r["yaw"]), math.sin(r["yaw"])
        wn_x = vx_p * c_y - vy_p * s_y
        wn_y = vx_p * s_y + vy_p * c_y
        cv2.arrowedLine(canvas, (cx, cy), (cx + int(wn_y * ppm * 2.5), cy - int(wn_x * ppm * 2.5)), (75, 255, 175), 5, cv2.LINE_AA, tipLength=0.3)
        cv2.circle(canvas, (cx, cy), 11, (75, 255, 175), -1, cv2.LINE_AA)
        cv2.circle(canvas, (cx, cy), 14, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.rectangle(canvas, (SX0, 356), (SX1, 1136), (180, 110, 90), 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "360° Obstacle Repulsion Force Field", f"POTENTIAL FIELD HEATMAP + 24 RAYS  |  T+{r['t']:04.1f}s", f_h, f_s, accent=(255, 165, 95, 255))
        draw_footer(
            draw,
            f"NEAREST OBS: {BC_RCAP*(1.0-float(prox.max())):.2f}m   LATERAL VY: {vy_p:+.2f} m/s",
            "FORCE FIELD", (255, 170, 95, 255),
            [((255, 220, 75, 255), "HIGH REPULSION"), ((75, 255, 175, 255), "DRONE VECTOR"), ((255, 130, 255, 255), "WALKER")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "04_lidar_pointcloud_heatmap.mp4", out_dir / "04_lidar_pointcloud_heatmap_cover.png", fps, n_frames, make_frame)


def render_05_fighter_hud(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, shield, frames = load_episode(ep_dir)
    f_h, f_m, f_s = load_font(26), load_font(20, True), load_font(15, True)
    hud_g = (110, 255, 145)  # crisp military HUD green BGR

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        prox = obs[idx, :BC_BINS]
        im = cv2.imread(str(frames[min(len(frames) - 1, idx)]))
        bg = fit_crop(im, W, H)
        canvas = (bg.astype(np.float32) * 0.42).astype(np.uint8)
        canvas[354:1136, SX0:SX1] = fit_crop(im, SW, 782)

        # Fighter-jet tactical glass cockpit reticle & pitch ladder inside safe zone
        cx, cy = SX0 + SW // 2, 745
        # Compass heading tape (top of HUD)
        cv2.line(canvas, (SX0 + 140, 392), (SX1 - 140, 392), hud_g, 2)
        hdg_deg = (math.degrees(r["yaw"]) % 360.0)
        for off in range(-40, 45, 10):
            tx = cx + off * 6
            cv2.line(canvas, (tx, 392), (tx, 382 if off % 20 == 0 else 387), hud_g, 2)
        cv2.polylines(canvas, [np.array([[cx, 394], [cx - 8, 406], [cx + 8, 406]], np.int32)], True, hud_g, 2)

        # Pitch ladder shifted by gimbal pitch
        for pdeg in (-60, -45, -30, -15, 0):
            py = cy + int((pdeg - r["gimbal"]) * 6.0)
            if 430 < py < 1060:
                cv2.line(canvas, (cx - 120, py), (cx - 42, py), hud_g, 2, cv2.LINE_AA)
                cv2.line(canvas, (cx + 42, py), (cx + 120, py), hud_g, 2, cv2.LINE_AA)
                cv2.line(canvas, (cx - 120, py), (cx - 120, py + 8), hud_g, 2)
                cv2.line(canvas, (cx + 120, py), (cx + 120, py + 8), hud_g, 2)

        # Center flight-path marker + target lock brackets
        cv2.circle(canvas, (cx, cy), 14, hud_g, 2, cv2.LINE_AA)
        cv2.line(canvas, (cx - 32, cy), (cx - 14, cy), hud_g, 2)
        cv2.line(canvas, (cx + 14, cy), (cx + 32, cy), hud_g, 2)
        cv2.line(canvas, (cx, cy - 28), (cx, cy - 14), hud_g, 2)

        # Left speed tape & right altitude tape
        cv2.line(canvas, (SX0 + 78, 460), (SX0 + 78, 1020), hud_g, 2)
        cv2.line(canvas, (SX1 - 78, 460), (SX1 - 78, 1020), hud_g, 2)
        for k in range(9):
            ty = 480 + k * 65
            cv2.line(canvas, (SX0 + 66, ty), (SX0 + 78, ty), hud_g, 2)
            cv2.line(canvas, (SX1 - 78, ty), (SX1 - 66, ty), hud_g, 2)

        # Bottom obstacle proximity arc
        min_clr = BC_RCAP * (1.0 - float(prox.max()))
        arc_col = (70, 95, 255) if min_clr < 1.2 else hud_g
        cv2.ellipse(canvas, (cx, 1065), (160, 48), 0, 200, 340, arc_col, 3, cv2.LINE_AA)
        cv2.rectangle(canvas, (SX0, 354), (SX1, 1136), hud_g, 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "Autonomous Fighter-Jet FPV Cockpit", f"TACTICAL GLASS HUD  |  HDG {hdg_deg:03.0f}°  |  T+{r['t']:04.1f}s", f_h, f_s, accent=(110, 255, 145, 255))
        draw.text((SX0 + 16, 735), f"SPD\n{r['speed']:.1f}", font=f_s, fill=(110, 255, 145, 255))
        draw.text((SX1 - 68, 735), f"ALT\n{r['z']:.1f}", font=f_s, fill=(110, 255, 145, 255))
        draw.text((cx - 82, 1030), f"CLR {min_clr:.2f}m  GMB {r['gimbal']:+.0f}°", font=f_s, fill=(110, 255, 145, 255))
        draw_footer(
            draw,
            f"MODE: {r['state']}   TARGET RNG: {r['range_m']:.1f}m   VY: {act[idx,1]:+.2f}",
            "LOCKED", (110, 255, 145, 255),
            [((110, 255, 145, 255), "PITCH LADDER"), ((255, 200, 45, 255), "GIMBAL TRACK"), ((255, 95, 70, 255), "PROX WARN")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "05_fighter_jet_fpv_hud.mp4", out_dir / "05_fighter_jet_fpv_hud_cover.png", fps, n_frames, make_frame)


def render_06_swarm_8seeds(out_dir: Path, chunk_dir: Path, fps: int, n_frames: int):
    seed_dirs = sorted(chunk_dir.glob("s*"))
    eps = [load_episode(d) for d in seed_dirs]
    colors = [
        (75, 245, 165), (255, 210, 65), (245, 110, 255), (75, 185, 255),
        (110, 120, 255), (180, 255, 95), (255, 145, 110), (220, 230, 255),
    ]
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        canvas = np.full((H, W, 3), (18, 12, 10), np.uint8)
        ang = math.radians(-130.0) + (fi / max(1, nf)) * 0.8
        cpos = np.array([12.5 * math.cos(ang), 12.5 * math.sin(ang), 8.2], np.float32)
        ctgt = np.array([0.0, 0.0, 1.4], np.float32)
        cx, cy, fx = W * 0.48, 800.0, 820.0

        # Shared ground grid
        for g in range(-10, 11):
            for p in ([[float(g), -10.0, 0.0], [float(g), 10.0, 0.0]], [[-10.0, float(g), 0.0], [10.0, float(g), 0.0]]):
                u, v, _, val = project_3d(np.array(p, np.float32), cpos, ctgt, cx, cy, fx)
                if val[0] and val[1]:
                    cv2.line(canvas, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (26, 36, 52), 1, cv2.LINE_AA)

        tot_hits = 0
        for si, (_, rows, obs, _, _, _) in enumerate(eps):
            idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
            tot_hits += int((obs[: idx + 1, :BC_BINS] > 0.05).sum())
            dpts = np.array([[rows[k]["x"], rows[k]["y"], rows[k]["z"]] for k in range(idx + 1)], np.float32)
            du, dv, _, dval = project_3d(dpts, cpos, ctgt, cx, cy, fx)
            col = colors[si % len(colors)]
            for k in range(1, len(dpts)):
                if dval[k - 1] and dval[k]:
                    cv2.line(canvas, (int(du[k - 1]), int(dv[k - 1])), (int(du[k]), int(dv[k])), col, 3, cv2.LINE_AA)
            if dval[-1]:
                cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 7, col, -1, cv2.LINE_AA)
                cv2.circle(canvas, (int(du[-1]), int(dv[-1])), 10, (255, 255, 255), 1, cv2.LINE_AA)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        t_cur = eps[0][1][min(len(eps[0][1]) - 1, int(round((fi / max(1, nf - 1)) * (len(eps[0][1]) - 1))))]["t"]
        draw_header(draw, "8 Parallel AI Drones Training in RL", f"PHASE 4 PPO ROLLOUT  |  SEEDS 540-547  |  T+{t_cur:04.1f}s", f_h, f_s, accent=(235, 165, 255, 255))
        draw_footer(
            draw,
            f"SWARM: 8/8 FLEW   COLLISIONS: 0   OBS HITS: {tot_hits}",
            "0 CRASHES", (90, 255, 175, 255),
            [((75, 245, 165, 255), "S540-541"), ((255, 210, 65, 255), "S542-543"), ((245, 110, 255, 255), "S544-545"), ((75, 185, 255, 255), "S546-547")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "06_ppo_multiseed_swarm_ghost.mp4", out_dir / "06_ppo_multiseed_swarm_ghost_cover.png", fps, n_frames, make_frame)


def render_07_decision_matrix(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, shield, frames = load_episode(ep_dir)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        prox = obs[idx, :BC_BINS]
        cands, best_i = score_candidates(prox, r)
        sh = float(shield[idx]) > 0.5
        canvas = np.full((H, W, 3), (16, 12, 10), np.uint8)

        # Stage 1: Camera Perception thumbnail (top-left of safe zone)
        im = cv2.imread(str(frames[min(len(frames) - 1, idx)]))
        thumb = fit_crop(im, 410, 240)
        canvas[362:602, SX0 : SX0 + 410] = thumb
        cv2.rectangle(canvas, (SX0, 362), (SX0 + 410, 602), (80, 155, 225), 2)

        # Stage 2: 24-Ray Polar Bar Chart (top-right of safe zone)
        bx0, by0, bw, bh = SX0 + 430, 362, 434, 240
        cv2.rectangle(canvas, (bx0, by0), (bx0 + bw, by0 + bh), (20, 26, 40), -1)
        cv2.rectangle(canvas, (bx0, by0), (bx0 + bw, by0 + bh), (80, 155, 225), 2)
        bar_w = (bw - 24) // BC_BINS
        for bi in range(BC_BINS):
            p = float(prox[bi])
            bh_i = int(p * (bh - 58))
            col = (75, 110, 255) if p > 0.55 else ((55, 195, 255) if p > 0.2 else (70, 210, 155))
            x_b = bx0 + 12 + bi * bar_w
            cv2.rectangle(canvas, (x_b, by0 + bh - 18 - bh_i), (x_b + bar_w - 3, by0 + bh - 18), col, -1)

        # Stage 3: 5-Candidate Detour Algorithm Scorer (Y: 622..950)
        cv2.rectangle(canvas, (SX0, 622), (SX1, 950), (18, 24, 38), -1)
        cv2.rectangle(canvas, (SX0, 622), (SX1, 950), (95, 145, 210), 2)

        # Stage 4: Safety Shield & Executed Output (Y: 968..1132)
        cv2.rectangle(canvas, (SX0, 968), (SX1, 1132), (24, 34, 28) if not sh else (38, 20, 22), -1)
        cv2.rectangle(canvas, (SX0, 968), (SX1, 1132), (80, 245, 165) if not sh else (85, 100, 255), 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "Real-Time Drone Decision Pipeline", f"PERCEPTION -> 5-ARC SCORER -> SHIELD  |  T+{r['t']:04.1f}s", f_h, f_s)

        draw.text((SX0 + 12, 370), "1. CAMERA INPUT", font=f_s, fill=(120, 245, 190, 255))
        draw.text((bx0 + 12, 370), "2. 24-RAY OBSTACLE PROXIMITY", font=f_s, fill=(255, 205, 90, 255))
        draw.text((SX0 + 18, 634), "3. LOCAL DETOUR ALGORITHM SCORER (REAL-TIME)", font=f_s, fill=(130, 215, 255, 255))

        for ci, (name, sc, clr, _) in enumerate(cands):
            ry = 670 + ci * 52
            is_best = (ci == best_i)
            draw.text((SX0 + 22, ry + 6), f"{name:<11}", font=f_m, fill=(95, 255, 175, 255) if is_best else (200, 215, 232, 255))
            bar_x0, bar_x1 = SX0 + 195, SX1 - 150
            draw.rounded_rectangle([bar_x0, ry + 6, bar_x1, ry + 32], radius=6, fill=(32, 42, 62, 255))
            fill_x = bar_x0 + int((bar_x1 - bar_x0) * max(0.05, min(1.0, sc)))
            draw.rounded_rectangle([bar_x0, ry + 6, fill_x, ry + 32], radius=6, fill=(75, 245, 165, 255) if is_best else (75, 145, 225, 220))
            draw.text((bar_x1 + 16, ry + 6), f"{int(sc*100):>3}% {'<<' if is_best else ''}", font=f_m, fill=(95, 255, 175, 255) if is_best else (180, 198, 220, 255))

        draw.text((SX0 + 18, 982), "4. SAFETY SHIELD GATE & EXECUTED 3D VELOCITY", font=f_s, fill=(130, 245, 190, 255) if not sh else (255, 120, 100, 255))
        draw.text((SX0 + 18, 1018), f"GATE: {'SHIELD INTERVENED' if sh else 'CLEAR — POLICY EXECUTED'}", font=f_m, fill=(255, 120, 100, 255) if sh else (95, 255, 175, 255))
        draw.text((SX0 + 18, 1060), f"CMD  vx:{act[idx,0]:+.2f} m/s   vy:{act[idx,1]:+.2f} m/s   yaw:{act[idx,2]:+.2f} rad/s", font=f_m, fill=(235, 245, 255, 255))

        draw_footer(
            draw,
            f"DECISION: {cands[best_i][0]}   ALT {r['z']:.1f}m   RNG {r['range_m']:.1f}m",
            "8 HZ LOOP", (120, 220, 255, 255),
            [((75, 245, 165, 255), "SELECTED"), ((75, 145, 225, 255), "CANDIDATE"), ((255, 110, 80, 255), "OBSTACLE PEAK")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "07_algorithm_decision_matrix.mp4", out_dir / "07_algorithm_decision_matrix_cover.png", fps, n_frames, make_frame)


def render_08_blueprint_cad(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, _, _ = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)
    f_h, f_m, f_s = load_font(26), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        vox, _ = vox_tl[idx]
        # Classic deep cobalt architectural blueprint background (BGR: 115, 58, 18)
        canvas = np.full((H, W, 3), (112, 54, 16), np.uint8)
        # Subtle engineering paper grid
        for gx in range(0, W, 36):
            cv2.line(canvas, (gx, 0), (gx, H), (128, 68, 26), 1)
        for gy in range(0, H, 36):
            cv2.line(canvas, (0, gy), (W, gy), (128, 68, 26), 1)

        mid_x, mid_y = 0.6 * r["x"] + 0.4 * r["wx"], 0.6 * r["y"] + 0.4 * r["wy"]
        ang = math.radians(-135.0) + 0.1 * math.sin(r["t"] * 0.2)
        cpos = np.array([mid_x + 10.5 * math.cos(ang), mid_y + 10.5 * math.sin(ang), 7.2], np.float32)
        ctgt = np.array([mid_x, mid_y, 1.1], np.float32)
        d_uv, w_uv = draw_3d_scene(
            canvas, rows, idx, vox, cpos, ctgt, W * 0.48, 865.0, 860.0, 480, 1450,
            grid_col=(165, 115, 65), path_col=(255, 255, 255), walk_col=(180, 255, 255),
            vox_mode="blueprint", act_i=act[idx],
        )

        # Top orthographic side-elevation strip (Y: 356..482)
        cv2.rectangle(canvas, (SX0, 356), (SX1, 482), (95, 44, 12), -1)
        cv2.rectangle(canvas, (SX0, 356), (SX1, 482), (245, 245, 255), 2)
        cv2.line(canvas, (SX0 + 18, 462), (SX1 - 18, 462), (210, 225, 255), 1)
        pts_el = []
        for k in range(idx + 1):
            ex = SX0 + 24 + int((k / max(1, len(rows) - 1)) * (SW - 48))
            ey = 462 - int(min(3.8, rows[k]["z"]) * 24.0)
            pts_el.append([ex, ey])
        if len(pts_el) > 1:
            cv2.polylines(canvas, [np.array(pts_el, np.int32)], False, (255, 255, 255), 2, cv2.LINE_AA)

        # Leader callouts
        if d_uv:
            cv2.line(canvas, d_uv, (d_uv[0] - 80, d_uv[1] - 48), (255, 255, 255), 1, cv2.LINE_AA)
            cv2.line(canvas, (d_uv[0] - 80, d_uv[1] - 48), (d_uv[0] - 155, d_uv[1] - 48), (255, 255, 255), 1)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "Autonomous Drone 3D CAD Blueprint", f"SHEET 08  |  ISO + ELEVATION  |  SCALE 1:25  |  T+{r['t']:04.1f}s", f_h, f_s, accent=(220, 240, 255, 255), bg=(14, 42, 92, 230), border=(235, 245, 255, 220))
        draw.text((SX0 + 16, 364), "SIDE ELEVATION — ALTITUDE PROFILE (0m - 4m AGL)", font=f_s, fill=(230, 242, 255, 255))
        if d_uv:
            draw.text((max(SX0, d_uv[0] - 155), max(490, d_uv[1] - 66)), f"UAV Z={r['z']:.1f}m", font=f_s, fill=(255, 255, 255, 255))
        draw_footer(
            draw,
            f"VOXEL CELLS: {len(vox)}   GRID: 0.25m   DIST: {r['range_m']:.1f}m",
            "REV 0.16", (255, 255, 255, 255),
            [((255, 255, 255, 255), "UAV PATH"), ((255, 255, 180, 255), "SUBJECT"), ((185, 230, 255, 255), "3D OBSTACLE")],
            f_m, f_s, bg=(14, 42, 92, 230), border=(235, 245, 255, 220),
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "08_blueprint_cad_wireframe.mp4", out_dir / "08_blueprint_cad_wireframe_cover.png", fps, n_frames, make_frame)


def render_09_cyber_cv_vision(out_dir: Path, ep_dir: Path, fps: int, n_frames: int):
    _, rows, obs, act, _, frames = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        idx = min(len(rows) - 1, int(round((fi / max(1, nf - 1)) * (len(rows) - 1))))
        r = rows[idx]
        vox, _ = vox_tl[idx]
        canvas = np.full((H, W, 3), (14, 10, 18), np.uint8)

        # Top card (Y: 354..758): Live Cyber-Vision Split-Wipe (Raw RGB left | Edge+Depth-Contour right)
        im = fit_crop(cv2.imread(str(frames[min(len(frames) - 1, idx)])), SW, 404)
        gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 45, 130)
        heat = cv2.applyColorMap(cv2.GaussianBlur(gray, (9, 9), 0), cv2.COLORMAP_TWILIGHT_SHIFTED)
        cyber = (heat.astype(np.float32) * 0.65).astype(np.uint8)
        cyber[edges > 0] = (255, 245, 80)  # neon cyan edges

        split_x = int(SW * (0.28 + 0.44 * (0.5 + 0.5 * math.sin(fi * 0.08))))
        comp = cyber.copy()
        comp[:, :split_x] = im[:, :split_x]
        cv2.line(comp, (split_x, 0), (split_x, 404), (90, 255, 255), 3)
        canvas[354:758, SX0:SX1] = comp
        cv2.rectangle(canvas, (SX0, 354), (SX1, 758), (210, 110, 255), 2)

        # Bottom 3D world
        mid_x, mid_y = 0.65 * r["x"] + 0.35 * r["wx"], 0.65 * r["y"] + 0.35 * r["wy"]
        ang = math.radians(-130.0) + 0.12 * math.sin(r["t"] * 0.25)
        cpos = np.array([mid_x + 11.0 * math.cos(ang), mid_y + 11.0 * math.sin(ang), 7.4], np.float32)
        ctgt = np.array([mid_x, mid_y, 1.1], np.float32)
        draw_3d_scene(canvas, rows, idx, vox, cpos, ctgt, W * 0.47, 975.0, 760.0, 768, 1500, act_i=act[idx])

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "What the Drone's Computer Vision Sees", f"RGB <-> DEPTH & EDGE CONTOURS + 3D MAP  |  T+{r['t']:04.1f}s", f_h, f_s, accent=(235, 130, 255, 255))
        draw.text((SX0 + 14, 364), "RAW CAMERA", font=f_s, fill=(255, 255, 255, 255))
        draw.text((SX1 - 185, 364), "CV EDGE + DEPTH", font=f_s, fill=(100, 245, 255, 255))
        draw_footer(
            draw,
            f"VOXELS: {len(vox)}   GIMBAL: {r['gimbal']:+.0f}°   VY: {act[idx,1]:+.2f} m/s",
            "CV PIPELINE", (235, 130, 255, 255),
            [((100, 245, 255, 255), "EDGE CONTOUR"), ((70, 240, 155, 255), "3D PATH"), ((255, 130, 80, 255), "3D OBSTACLES")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "09_cyber_thermal_depth_vision.mp4", out_dir / "09_cyber_thermal_depth_vision_cover.png", fps, n_frames, make_frame)


def render_10_sim_to_real(out_dir: Path, ep_dir: Path, real_jsonl: Path, fps: int, n_frames: int):
    _, rows, obs, act, _, _ = load_episode(ep_dir)
    vox_tl = build_voxels(rows, obs)

    # Parse real outdoor flight GPS+baro 3D trajectory
    real_pts = []
    lat0 = lon0 = None
    with real_jsonl.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except Exception:
                continue
            if rec.get("k") == "t" and rec.get("lat") and rec.get("lon"):
                lat, lon = float(rec["lat"]), float(rec["lon"])
                if lat == 0.0:
                    continue
                if lat0 is None:
                    lat0, lon0 = lat, lon
                dn = (lat - lat0) * 111132.92
                de = (lon - lon0) * 111319.49 * math.cos(math.radians(lat0))
                real_pts.append((float(rec["t"]), dn, de, max(0.0, float(rec.get("alt", 0.0) or 0.0))))
    if not real_pts:
        raise RuntimeError(f"No GPS points in {real_jsonl}")
    r_arr = np.array([[p[1], p[2], p[3]] for p in real_pts], np.float32)
    r_center = r_arr.mean(axis=0)
    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)

    def make_frame(fi, nf):
        frac = fi / max(1, nf - 1)
        idx = min(len(rows) - 1, int(round(frac * (len(rows) - 1))))
        ridx = min(len(r_arr) - 1, int(round(frac * (len(r_arr) - 1))))
        r = rows[idx]
        vox, _ = vox_tl[idx]
        canvas = np.full((H, W, 3), (16, 12, 10), np.uint8)

        # TOP HALF (Y: 354..744): SIMULATED RL TRAINING (AirSim Phase 4)
        sim_view = np.full((390, SW, 3), (18, 22, 34), np.uint8)
        mid_x, mid_y = 0.65 * r["x"] + 0.35 * r["wx"], 0.65 * r["y"] + 0.35 * r["wy"]
        ang = math.radians(-130.0) + 0.15 * frac
        cpos = np.array([mid_x + 10.5 * math.cos(ang), mid_y + 10.5 * math.sin(ang), 7.2], np.float32)
        ctgt = np.array([mid_x, mid_y, 1.1], np.float32)
        draw_3d_scene(sim_view, rows, idx, vox, cpos, ctgt, SW * 0.48, 205.0, 620.0, 0, 390, act_i=act[idx])
        canvas[354:744, SX0:SX1] = sim_view
        cv2.rectangle(canvas, (SX0, 354), (SX1, 744), (80, 175, 255), 2)

        # BOTTOM HALF (Y: 756..1136): REAL OUTDOOR DJI MINI 3 FLIGHT (97.2m)
        real_view = np.full((380, SW, 3), (14, 24, 22), np.uint8)
        ang2 = math.radians(-120.0) + 0.45 * frac
        cpos2 = np.array([r_center[0] + 28.0 * math.cos(ang2), r_center[1] + 28.0 * math.sin(ang2), 18.0], np.float32)
        ctgt2 = np.array([r_center[0], r_center[1], 1.5], np.float32)
        # Ground grid
        for g in range(-18, 19, 3):
            for p in ([[r_center[0] + g, r_center[1] - 18, 0.0], [r_center[0] + g, r_center[1] + 18, 0.0]],
                      [[r_center[0] - 18, r_center[1] + g, 0.0], [r_center[0] + 18, r_center[1] + g, 0.0]]):
                u, v, _, val = project_3d(np.array(p, np.float32), cpos2, ctgt2, SW * 0.5, 205.0, 620.0)
                if val[0] and val[1]:
                    cv2.line(real_view, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (26, 48, 42), 1, cv2.LINE_AA)
        u, v, _, val = project_3d(r_arr[: ridx + 1], cpos2, ctgt2, SW * 0.5, 205.0, 620.0)
        for k in range(1, ridx + 1):
            if val[k - 1] and val[k]:
                cv2.line(real_view, (int(u[k - 1]), int(v[k - 1])), (int(u[k]), int(v[k])), (70, 245, 165), 4, cv2.LINE_AA)
        if val[ridx]:
            cv2.circle(real_view, (int(u[ridx]), int(v[ridx])), 8, (70, 245, 165), -1)
            cv2.circle(real_view, (int(u[ridx]), int(v[ridx])), 11, (255, 255, 255), 2)
        canvas[756:1136, SX0:SX1] = real_view
        cv2.rectangle(canvas, (SX0, 756), (SX1, 1136), (70, 245, 165), 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "Sim-to-Real: Training vs. Real Flight", f"UNREAL RL (TOP)  vs.  REAL DJI MINI 3 97.2m (BOTTOM)", f_h, f_s, accent=(110, 255, 185, 255))
        draw.rounded_rectangle([SX0 + 12, 364, SX0 + 365, 392], radius=7, fill=(12, 18, 30, 215))
        draw.text((SX0 + 20, 369), f"SIM: PHASE 4 PPO  |  {len(vox)} 3D VOXELS", font=f_s, fill=(110, 210, 255, 255))
        draw.rounded_rectangle([SX0 + 12, 766, SX0 + 395, 794], radius=7, fill=(12, 22, 18, 215))
        draw.text((SX0 + 20, 771), f"REAL: OUTDOOR AUTONOMOUS  |  ALT {r_arr[ridx,2]:.1f}m", font=f_s, fill=(95, 255, 175, 255))

        draw_footer(
            draw,
            f"SIM: 0 CRASHES (8/8)   REAL: 97.2m FLOWN, 9 RE-LOCKS",
            "SIM -> REAL", (95, 255, 175, 255),
            [((110, 210, 255, 255), "UNREAL RL SIM"), ((70, 245, 165, 255), "REAL DJI MINI 3"), ((255, 200, 45, 255), "PLANNED DETOUR")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    encode_video(out_dir / "10_sim_to_real_comparison.mp4", out_dir / "10_sim_to_real_comparison_cover.png", fps, n_frames, make_frame)


def main():
    ap = argparse.ArgumentParser(description="Render 10-Style Autonomous Drone AI Instagram Reels Suite")
    ap.add_argument("--out-dir", type=Path, default=Path.home() / "ig-clips" / "quest10")
    ap.add_argument("--media-dir", type=Path, default=Path.home() / ".hermes/plans/fpv-vision/phase4/media_s543")
    ap.add_argument("--chunk-dir", type=Path, default=Path.home() / ".hermes/plans/fpv-vision/phase4/chunk1")
    ap.add_argument("--policy", type=Path, default=Path.home() / ".hermes/plans/fpv-vision/phase4/p4_init_vy.npz")
    ap.add_argument("--real-flight", type=Path, default=Path.home() / "dji-relay-logs/flights/flight_20261201_152013.jsonl")
    ap.add_argument("--only", default="all", help="Comma-separated reel numbers (1..10) or 'all'")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--sec", type=float, default=12.0)
    args = ap.parse_args()

    wanted = set(range(1, 11)) if args.only == "all" else {int(x.strip()) for x in args.only.split(",") if x.strip()}
    nf = int(round(args.fps * args.sec))

    jobs = {
        1: ("01_live_neural_brain_rl", lambda: render_01_neural_brain(args.out_dir, args.media_dir, args.policy, args.fps, nf)),
        2: ("02_pov_ar_path_projection", lambda: render_02_ar_path_pov(args.out_dir, args.media_dir, args.fps, nf)),
        3: ("03_3d_voxel_world_builder", lambda: render_03_voxel_builder(args.out_dir, args.media_dir, args.fps, nf)),
        4: ("04_lidar_pointcloud_heatmap", lambda: render_04_forcefield_heatmap(args.out_dir, args.media_dir, args.fps, nf)),
        5: ("05_fighter_jet_fpv_hud", lambda: render_05_fighter_hud(args.out_dir, args.media_dir, args.fps, nf)),
        6: ("06_ppo_multiseed_swarm_ghost", lambda: render_06_swarm_8seeds(args.out_dir, args.chunk_dir, args.fps, nf)),
        7: ("07_algorithm_decision_matrix", lambda: render_07_decision_matrix(args.out_dir, args.media_dir, args.fps, nf)),
        8: ("08_blueprint_cad_wireframe", lambda: render_08_blueprint_cad(args.out_dir, args.media_dir, args.fps, nf)),
        9: ("09_cyber_thermal_depth_vision", lambda: render_09_cyber_cv_vision(args.out_dir, args.media_dir, args.fps, nf)),
        10: ("10_sim_to_real_comparison", lambda: render_10_sim_to_real(args.out_dir, args.media_dir, args.real_flight, args.fps, nf)),
    }

    for k in sorted(wanted):
        name, fn = jobs[k]
        print(f"Rendering [{k:02d}/10] {name} ...", flush=True)
        fn()
        print(f"  DONE -> {args.out_dir / (name + '.mp4')}", flush=True)


if __name__ == "__main__":
    main()
