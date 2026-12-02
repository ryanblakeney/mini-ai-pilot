#!/usr/bin/env python3
"""
visloc-rs 3D Gaussian Splatting & SfM Instagram Reels Renderer (9:16 1080x1920).

Reads a completed `visloc-rs` `gsplat_photos` + `gsplat_eval` run directory:
  - `<run>/sparse/0/images.txt`   (recovered camera poses & frustums)
  - `<run>/sparse/0/points3D.txt` (colored 3D SfM point cloud)
  - `<run>/images/` or `--images` (original drone camera frames)
  - `<run>/renders/`              (rendered 3D Gaussian Splat views from gsplat_eval)

Produces 3 distinct 9:16 Instagram Reels (H.264 yuv420p +faststart, IG safe zones X:72..936 Y:278..1240):
  1. visloc_01_raw_vs_3dgs_split.mp4       (Raw Drone POV vs Trained 3D Gaussian Splat + Wipe)
  2. visloc_02_sfm_pointcloud_orbit.mp4    (Orbiting Colored 3D SfM Point Cloud + Camera Frustums)
  3. visloc_03_pointcloud_to_splat_reveal.mp4 (3-Stage Reveal: SfM Points -> 3DGS Splat -> Drone POV)
"""
import argparse
import glob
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


def qvec2rotmat(qvec: np.ndarray) -> np.ndarray:
    w, x, y, z = qvec
    return np.array([
        [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
        [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
        [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
    ], dtype=np.float32)


def parse_colmap_sparse(sparse_dir: Path):
    """Parse COLMAP text images.txt & points3D.txt -> (cameras, pts_xyz, pts_bgr)."""
    cams = []
    img_txt = sparse_dir / "images.txt"
    if img_txt.exists():
        lines = [l.strip() for l in img_txt.read_text(encoding="utf-8").splitlines() if l.strip() and not l.startswith("#")]
        for i in range(0, len(lines), 2):
            parts = lines[i].split()
            if len(parts) < 10:
                continue
            q = np.array([float(parts[1]), float(parts[2]), float(parts[3]), float(parts[4])], dtype=np.float32)
            t = np.array([float(parts[5]), float(parts[6]), float(parts[7])], dtype=np.float32)
            name = " ".join(parts[9:])
            R = qvec2rotmat(q)
            C = -R.T @ t  # camera center in world coords
            cams.append({"name": name, "R": R, "t": t, "C": C})
    cams.sort(key=lambda c: c["name"])

    pts, cols = [], []
    pts_txt = sparse_dir / "points3D.txt"
    if pts_txt.exists():
        for line in pts_txt.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 7:
                continue
            pts.append([float(parts[1]), float(parts[2]), float(parts[3])])
            # COLMAP is RGB -> store BGR for OpenCV
            cols.append([int(parts[6]), int(parts[5]), int(parts[4])])
    pts_arr = np.array(pts, dtype=np.float32) if pts else np.zeros((0, 3), dtype=np.float32)
    cols_arr = np.array(cols, dtype=np.uint8) if cols else np.zeros((0, 3), dtype=np.uint8)
    return cams, pts_arr, cols_arr


def fit_crop(img: np.ndarray, tw: int, th: int) -> np.ndarray:
    ph, pw = img.shape[:2]
    tar, car = tw / th, pw / ph
    if car < tar:
        nh = int(pw / tar)
        y0 = max(0, (ph - nh) // 2)
        img = img[y0 : y0 + nh, :]
    else:
        nw = int(ph * tar)
        x0 = max(0, (pw - nw) // 2)
        img = img[:, x0 : x0 + nw]
    return cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)


def match_pairs(images_dir: Path, renders_dir: Path):
    """Pair original drone frames with visloc-rs rendered 3DGS frames."""
    origs = {p.stem: p for p in sorted(images_dir.glob("*"))}
    rends = sorted([p for p in renders_dir.rglob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg")]) if renders_dir.exists() else []
    pairs = []
    for rp in rends:
        stem = rp.stem
        # Match exact stem or prefix/suffix stem (e.g. render_f00004.png or f00004_pred.png)
        op = origs.get(stem)
        if op is None:
            for k, v in origs.items():
                if k in stem or stem in k:
                    op = v
                    break
        if op is not None:
            pairs.append((op, rp))
    if not pairs and rends:
        orig_list = sorted(images_dir.glob("*"))
        for i, rp in enumerate(rends):
            op = orig_list[min(len(orig_list) - 1, int(round(i * (len(orig_list) - 1) / max(1, len(rends) - 1))))]
            pairs.append((op, rp))
    return pairs


def project_pts(pts: np.ndarray, cam_pos: np.ndarray, cam_target: np.ndarray, up_w: np.ndarray, cx: float, cy: float, fx: float):
    fwd = cam_target - cam_pos
    fwd /= max(1e-6, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, up_w)
    rn = float(np.linalg.norm(right))
    right = right / rn if rn > 1e-6 else np.array([1.0, 0.0, 0.0], np.float32)
    up = np.cross(right, fwd)
    rel = pts - cam_pos[None, :]
    zc = rel @ fwd
    xc = rel @ right
    yc = rel @ up
    val = zc > 0.15
    u = cx + fx * (xc / np.where(val, zc, 1.0))
    v = cy - fx * (yc / np.where(val, zc, 1.0))
    return u, v, zc, val


def draw_header(draw, title: str, sub: str, f_h, f_s, accent=(110, 230, 255, 255)):
    draw.rounded_rectangle([SX0, 278, SX1, 344], radius=14, fill=(12, 18, 30, 225), outline=(70, 115, 165, 195), width=2)
    draw.text((SX0 + 18, 286), title, font=f_h, fill=(245, 250, 255, 255))
    draw.text((SX0 + 18, 320), sub, font=f_s, fill=accent)


def draw_footer(draw, line1: str, tag: str, tag_col, legend, f_m, f_s):
    draw.rounded_rectangle([SX0, 1146, SX1, 1238], radius=14, fill=(12, 18, 30, 225), outline=(70, 115, 165, 195), width=2)
    draw.text((SX0 + 18, 1156), line1, font=f_m, fill=(235, 245, 255, 255))
    draw.text((SX1 - 16 - len(tag) * 13, 1156), tag, font=f_m, fill=tag_col)
    lx, ly = SX0 + 18, 1200
    for col, lbl in legend:
        draw.ellipse([lx, ly + 3, lx + 12, ly + 15], fill=col)
        draw.text((lx + 18, ly), lbl, font=f_s, fill=(210, 226, 242, 255))
        lx += 18 + len(lbl) * 10 + 18


def encode_video(out_path: Path, cover_path: Path, fps: int, n_frames: int, frame_fn, cover_frac: float = 0.55):
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = find_ffmpeg()
    cmd = [
        ffmpeg, "-y",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "19",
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
        raise RuntimeError(f"ffmpeg failed: {err.decode('utf-8', errors='replace')[-400:]}")
    if cover_path and cov_frame is not None:
        cover_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(cover_path), cov_frame[225:1575, 0:W])


def main():
    ap = argparse.ArgumentParser(description="Render 3 visloc-rs 9:16 Instagram Reels")
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("--images-dir", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, default=Path.home() / "ig-clips" / "visloc_reels")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--sec", type=float, default=12.0)
    args = ap.parse_args()

    cams, pts_xyz, pts_bgr = parse_colmap_sparse(args.run_dir / "sparse" / "0")
    pairs = match_pairs(args.images_dir, args.run_dir / "renders")
    print(f"Loaded {len(cams)} cameras, {len(pts_xyz)} SfM 3D points, {len(pairs)} Raw<->3DGS render pairs")

    # Trim extreme outlier SfM points (keep 2nd..98th percentile around median)
    if len(pts_xyz) > 50:
        med = np.median(pts_xyz, axis=0)
        dists = np.linalg.norm(pts_xyz - med[None, :], axis=1)
        p95 = float(np.percentile(dists, 94))
        keep = dists <= max(1.0, p95)
        pts_xyz = pts_xyz[keep]
        pts_bgr = pts_bgr[keep]
        # Subsample if huge (>60k) for fast crisp rendering
        if len(pts_xyz) > 45000:
            sel = np.linspace(0, len(pts_xyz) - 1, 45000, dtype=int)
            pts_xyz, pts_bgr = pts_xyz[sel], pts_bgr[sel]

    cam_centers = np.array([c["C"] for c in cams], dtype=np.float32) if cams else np.zeros((1, 3), np.float32)
    scene_center = np.median(pts_xyz, axis=0) if len(pts_xyz) else cam_centers.mean(axis=0)
    scene_rad = max(2.0, float(np.percentile(np.linalg.norm(pts_xyz - scene_center[None, :], axis=1), 75)) if len(pts_xyz) else 5.0)
    # COLMAP convention: +Y is typically down -> up_w = [0, -1, 0]
    up_w = np.array([0.0, -1.0, 0.0], dtype=np.float32)

    f_h, f_m, f_s = load_font(27), load_font(20, True), load_font(15, True)
    nf = int(round(args.fps * args.sec))

    # Preload paired images (fast — ~90 small 960x540 frames)
    loaded_pairs = []
    for op, rp in pairs:
        oim = cv2.imread(str(op))
        rim = cv2.imread(str(rp))
        if oim is not None and rim is not None:
            loaded_pairs.append((oim, rim, op.name))

    def draw_pointcloud_view(canvas: np.ndarray, frac: float, cy_px: float = 760.0, fx_px: float = 820.0, clip_y0: int = 350, clip_y1: int = 1140, n_cams_show: int | None = None):
        ang = -0.6 + frac * 1.45
        elev = 0.35 + 0.12 * math.sin(frac * math.pi * 2)
        dist = scene_rad * 1.85
        cam_pos = scene_center + np.array([
            dist * math.cos(ang) * math.cos(elev),
            -dist * math.sin(elev),
            dist * math.sin(ang) * math.cos(elev),
        ], dtype=np.float32)
        u, v, zc, val = project_pts(pts_xyz, cam_pos, scene_center, up_w, W * 0.48, cy_px, fx_px)
        mask = val & (u >= SX0) & (u < SX1) & (v >= clip_y0) & (v < clip_y1)
        ui = u[mask].astype(np.int32)
        vi = v[mask].astype(np.int32)
        ci = pts_bgr[mask]
        zi = zc[mask]
        order = np.argsort(zi)[::-1]
        for k in order:
            px, py = int(ui[k]), int(vi[k])
            b, g, r_c = int(ci[k, 0]), int(ci[k, 1]), int(ci[k, 2])
            canvas[py, px] = (b, g, r_c)
            if py + 1 < clip_y1 and px + 1 < SX1:
                canvas[py + 1, px] = (b, g, r_c)
                canvas[py, px + 1] = (b, g, r_c)
                canvas[py + 1, px + 1] = (b, g, r_c)

        # Draw recovered camera frustums & trajectory
        m_cams = len(cams) if n_cams_show is None else min(len(cams), max(1, n_cams_show))
        if m_cams > 0:
            cu, cv_, _, cval = project_pts(cam_centers[:m_cams], cam_pos, scene_center, up_w, W * 0.48, cy_px, fx_px)
            for k in range(1, m_cams):
                if cval[k - 1] and cval[k]:
                    cv2.line(canvas, (int(cu[k - 1]), int(cv_[k - 1])), (int(cu[k]), int(cv_[k])), (95, 255, 175), 3, cv2.LINE_AA)
            # Draw mini pyramid frustums every 3rd camera
            fs = scene_rad * 0.055
            for k in range(0, m_cams, max(1, m_cams // 24)):
                c = cams[k]
                R_t = c["R"].T
                C = c["C"]
                corners_cam = np.array([
                    [0, 0, 0],
                    [-fs, -fs * 0.6, fs * 1.4],
                    [fs, -fs * 0.6, fs * 1.4],
                    [fs, fs * 0.6, fs * 1.4],
                    [-fs, fs * 0.6, fs * 1.4],
                ], dtype=np.float32)
                corners_w = (corners_cam @ R_t.T) + C[None, :]
                fu, fv, _, fval = project_pts(corners_w, cam_pos, scene_center, up_w, W * 0.48, cy_px, fx_px)
                if np.all(fval):
                    col = (255, 215, 70) if k == m_cams - 1 else (235, 185, 65)
                    p0 = (int(fu[0]), int(fv[0]))
                    for j in range(1, 5):
                        pj = (int(fu[j]), int(fv[j]))
                        pn = (int(fu[1 + (j % 4)]), int(fv[1 + (j % 4)]))
                        cv2.line(canvas, p0, pj, col, 1, cv2.LINE_AA)
                        cv2.line(canvas, pj, pn, col, 1, cv2.LINE_AA)
            if cval[m_cams - 1]:
                cv2.circle(canvas, (int(cu[m_cams - 1]), int(cv_[m_cams - 1])), 7, (95, 255, 175), -1)
                cv2.circle(canvas, (int(cu[m_cams - 1]), int(cv_[m_cams - 1])), 10, (255, 255, 255), 2)

    # ------------------------------------------------------------------
    # REEL 1: Raw Drone Camera POV vs visloc-rs 3D Gaussian Splat Split
    # ------------------------------------------------------------------
    if loaded_pairs:
        def make_r1(fi, total):
            frac = fi / max(1, total - 1)
            pi = min(len(loaded_pairs) - 1, int(round(frac * (len(loaded_pairs) - 1))))
            oim, rim, name = loaded_pairs[pi]
            canvas = np.full((H, W, 3), (14, 12, 10), np.uint8)
            # Top: Raw Drone POV (386px), Bottom: Trained 3DGS Splat (386px)
            top = fit_crop(oim, SW, 384)
            bot = fit_crop(rim, SW, 384)
            canvas[354:738, SX0:SX1] = top
            canvas[752:1136, SX0:SX1] = bot
            cv2.rectangle(canvas, (SX0, 354), (SX1, 738), (90, 185, 255), 2)
            cv2.rectangle(canvas, (SX0, 752), (SX1, 1136), (95, 245, 175), 2)

            pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(pil, "RGBA")
            draw_header(draw, "Drone Video -> 3D Gaussian Splat", f"VISLOC-RS (PURE RUST + WGPU)  |  {len(cams)} POSES  |  {name}", f_h, f_s)
            draw.rounded_rectangle([SX0 + 12, 364, SX0 + 310, 392], radius=7, fill=(10, 16, 26, 215))
            draw.text((SX0 + 20, 369), "INPUT: DRONE CAMERA POV", font=f_s, fill=(120, 210, 255, 255))
            draw.rounded_rectangle([SX0 + 12, 762, SX0 + 388, 790], radius=7, fill=(10, 22, 18, 215))
            draw.text((SX0 + 20, 767), "OUTPUT: 3D GAUSSIAN SPLAT (RUST)", font=f_s, fill=(100, 250, 180, 255))
            draw_footer(
                draw,
                f"SFM POINTS: {len(pts_xyz):,}   CAMERAS: {len(cams)}   NO COLMAP/CUDA",
                "3DGS LIVE", (100, 250, 180, 255),
                [((120, 210, 255, 255), "DRONE INPUT"), ((100, 250, 180, 255), "3D GAUSSIAN SPLAT"), ((255, 210, 70, 255), "VULKAN WGPU")],
                f_m, f_s,
            )
            return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

        print("Rendering [1/3] visloc_01_raw_vs_3dgs_split.mp4 ...", flush=True)
        encode_video(args.out_dir / "visloc_01_raw_vs_3dgs_split.mp4", args.out_dir / "visloc_01_raw_vs_3dgs_split_cover.png", args.fps, nf, make_r1)

    # ------------------------------------------------------------------
    # REEL 2: Orbiting Colored 3D SfM Point Cloud + Camera Frustums
    # ------------------------------------------------------------------
    def make_r2(fi, total):
        frac = fi / max(1, total - 1)
        canvas = np.full((H, W, 3), (16, 12, 10), np.uint8)
        n_show = max(1, int(round(min(1.0, frac * 1.25) * len(cams))))
        draw_pointcloud_view(canvas, frac, cy_px=750.0, fx_px=860.0, clip_y0=350, clip_y1=1140, n_cams_show=n_show)
        cv2.rectangle(canvas, (SX0, 354), (SX1, 1136), (65, 95, 140), 2)

        pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil, "RGBA")
        draw_header(draw, "3D World Reconstructed in Pure Rust", f"VISLOC-RS SFM  |  {len(pts_xyz):,} 3D POINTS  |  {n_show}/{len(cams)} CAMERAS", f_h, f_s, accent=(255, 215, 85, 255))
        draw_footer(
            draw,
            f"RECOVERED POSES: {n_show}/{len(cams)}   LANDMARKS: {len(pts_xyz):,}",
            "RUST SFM", (255, 215, 85, 255),
            [((95, 255, 175, 255), "DRONE PATH"), ((255, 215, 70, 255), "CAMERA FRUSTUMS"), ((140, 200, 255, 255), "RGB 3D POINTS")],
            f_m, f_s,
        )
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    print("Rendering [2/3] visloc_02_sfm_pointcloud_orbit.mp4 ...", flush=True)
    encode_video(args.out_dir / "visloc_02_sfm_pointcloud_orbit.mp4", args.out_dir / "visloc_02_sfm_pointcloud_orbit_cover.png", args.fps, nf, make_r2)

    # ------------------------------------------------------------------
    # REEL 3: 3-Stage Photogrammetry Wipe (SfM Points -> 3DGS Splat -> Raw POV)
    # ------------------------------------------------------------------
    if loaded_pairs:
        def make_r3(fi, total):
            frac = fi / max(1, total - 1)
            pi = min(len(loaded_pairs) - 1, int(round(frac * (len(loaded_pairs) - 1))))
            oim, rim, _ = loaded_pairs[pi]
            canvas = np.full((H, W, 3), (14, 10, 14), np.uint8)

            # Main 782px tall cinema viewport inside safe zone (Y: 354..1136)
            raw_v = fit_crop(oim, SW, 782)
            splat_v = fit_crop(rim, SW, 782)

            if frac < 0.35:
                # Stage 1: SfM 3D Point Cloud + Camera Frustums growing
                draw_pointcloud_view(canvas, frac * 2.0, cy_px=750.0, fx_px=860.0, clip_y0=354, clip_y1=1136, n_cams_show=max(1, int(round((frac / 0.35) * len(cams)))))
                stage_lbl = "STAGE 1/3: SFM 3D POINT CLOUD + FRUSTUMS"
                stage_col = (255, 215, 85, 255)
            elif frac < 0.50:
                # Cross-dissolve SfM -> 3D Gaussian Splat
                alpha = (frac - 0.35) / 0.15
                draw_pointcloud_view(canvas, frac * 2.0, cy_px=750.0, fx_px=860.0, clip_y0=354, clip_y1=1136)
                roi = canvas[354:1136, SX0:SX1]
                canvas[354:1136, SX0:SX1] = cv2.addWeighted(splat_v, alpha, roi, 1.0 - alpha, 0.0)
                stage_lbl = "STAGE 2/3: DISSOLVING INTO 3D GAUSSIAN SPLAT"
                stage_col = (100, 250, 180, 255)
            else:
                # Stage 3: Animated wipe between Trained 3DGS Splat (left) & Raw Drone Camera (right)
                w_frac = 0.18 + 0.64 * (0.5 + 0.5 * math.sin((frac - 0.5) * math.pi * 3.0))
                wx = int(SW * w_frac)
                comp = raw_v.copy()
                comp[:, :wx] = splat_v[:, :wx]
                cv2.line(comp, (wx, 0), (wx, 782), (95, 255, 180), 4)
                canvas[354:1136, SX0:SX1] = comp
                stage_lbl = "STAGE 3/3: 3D GAUSSIAN SPLAT (LEFT) vs RAW (RIGHT)"
                stage_col = (120, 225, 255, 255)

            cv2.rectangle(canvas, (SX0, 354), (SX1, 1136), (95, 225, 195), 2)
            pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(pil, "RGBA")
            draw_header(draw, "From Drone Pixels to Photoreal 3D", f"VISLOC-RS  |  SFM -> 3D GAUSSIAN SPLATTING  |  VULKAN", f_h, f_s, accent=stage_col)
            draw.rounded_rectangle([SX0 + 12, 366, SX1 - 12, 398], radius=8, fill=(10, 16, 26, 210))
            draw.text((SX0 + 22, 372), stage_lbl, font=f_s, fill=stage_col)
            draw_footer(
                draw,
                f"RUST + WGPU (RX 6600 XT)   {len(cams)} POSES   {len(pts_xyz):,} PTS",
                "3DGS REVEAL", (100, 250, 180, 255),
                [((255, 215, 85, 255), "SFM CLOUD"), ((100, 250, 180, 255), "3D GAUSSIAN SPLAT"), ((120, 225, 255, 255), "RAW DRONE POV")],
                f_m, f_s,
            )
            return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

        print("Rendering [3/3] visloc_03_pointcloud_to_splat_reveal.mp4 ...", flush=True)
        encode_video(args.out_dir / "visloc_03_pointcloud_to_splat_reveal.mp4", args.out_dir / "visloc_03_pointcloud_to_splat_reveal_cover.png", args.fps, nf, make_r3, cover_frac=0.72)

    print("ALL VISLOC REELS DONE!")


if __name__ == "__main__":
    main()
