#!/usr/bin/env python3
"""
9:16 (1080x1920) Instagram Reels Telemetry HUD Renderer for Drone Relay & FPV clips.

Respects verified Instagram Reels 1080x1920 UI safe zones:
  - Top unsafe:    0..269 px   (Reels header / camera UI)
  - Bottom unsafe: 1249..1920  (Account name, captions, audio bar)
  - Left unsafe:   0..65 px
  - Right unsafe:  940..1080   (Like / Comment / Share / Remix stack)
  - Profile 3:4 grid crop: Y = 240..1680 px

Usage:
  python3 tools/render_ig_hud.py \
      --video ~/ig-clips/2026-11-30_forest_follow_avoid_hud_share.mp4 \
      --flight ~/dji-relay-logs/flights/flight_20261201_132032.jsonl \
      --hook "Teaching a $300 Mavic Mini to dodge trees" \
      --sub "115 KB ONNX · 1 ms infer · 0 obstacle sensors" \
      --out ~/ig-clips/ig_hud_preview.mp4 \
      --cover-out ~/ig-clips/ig_hud_cover_4x5.png \
      --max-sec 10
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import tempfile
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
    raise RuntimeError("ffmpeg binary not found in PATH or ~/.venvs/*/imageio_ffmpeg")


def load_font(size: int, mono: bool = False) -> ImageFont.FreeTypeFont:
    candidates = (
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
    for p in candidates:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def load_flight_samples(path: Path | None) -> list[dict]:
    """Extract POLICY-mode (or general) telemetry+command timeline from flight_*.jsonl."""
    if not path or not path.exists():
        return []
    telem_last = {"alt": 2.1, "batt": 95, "gimbal": -12.0, "yaw": 0.0}
    samples = []
    t0 = None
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
                telem_last = {
                    "alt": float(r.get("alt", 0.0) or 0.0),
                    "batt": int(r.get("batt", 95) or 95),
                    "gimbal": float(r.get("gimbal", 0.0) or 0.0),
                    "yaw": float(r.get("yaw", 0.0) or 0.0),
                }
            elif k == "c" and r.get("mode") == "POLICY":
                t = float(r.get("t", 0.0))
                if t0 is None:
                    t0 = t
                samples.append({
                    "sec": (t - t0) / 1000.0,
                    "mode": "POLICY V2",
                    "sf": max(0.0, float(r.get("sf", 0.0) or 0.0)),
                    "sy": float(r.get("sy", 0.0) or 0.0),
                    "why": str(r.get("why", "") or ""),
                    **telem_last,
                })
    return samples


def wrap_text(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, max_w: int) -> list[str]:
    words = text.split()
    lines, cur = [], ""
    for w in words:
        test = f"{cur} {w}".strip()
        if draw.textbbox((0, 0), test, font=font)[2] <= max_w:
            cur = test
        else:
            if cur:
                lines.append(cur)
            cur = w
    if cur:
        lines.append(cur)
    return lines


def draw_hud_frame(
    src_bgr: np.ndarray,
    hook: str,
    sub: str,
    sample: dict | None,
    sec: float,
    fonts: dict,
) -> np.ndarray:
    # 1. Full-bleed blurred dark background from source frame
    sh, sw = src_bgr.shape[:2]
    scale_bg = max(W / sw, H / sh)
    bg = cv2.resize(src_bgr, (int(sw * scale_bg), int(sh * scale_bg)), interpolation=cv2.INTER_LINEAR)
    by0 = max(0, (bg.shape[0] - H) // 2)
    bx0 = max(0, (bg.shape[1] - W) // 2)
    bg = bg[by0 : by0 + H, bx0 : bx0 + W]
    bg = cv2.GaussianBlur(bg, (51, 51), 0)
    bg = (bg.astype(np.float32) * 0.28).astype(np.uint8)

    # 2. Sharp hero video inside safe zone (X: 72..936 -> width 864, height ~486 for 16:9)
    hero_w = SAFE_X1 - SAFE_X0
    hero_h = min(520, int(hero_w * sh / sw))
    hero = cv2.resize(src_bgr, (hero_w, hero_h), interpolation=cv2.INTER_AREA)
    hero_y0 = 468
    bg[hero_y0 : hero_y0 + hero_h, SAFE_X0 : SAFE_X0 + hero_w] = hero

    # Convert to PIL RGBA for crisp typography & translucent HUD panels
    img = Image.fromarray(cv2.cvtColor(bg, cv2.COLOR_BGR2RGB)).convert("RGBA")
    overlay = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(overlay)

    # Top hook panel (inside safe zone Y = 278..452)
    d.rounded_rectangle([SAFE_X0, 278, SAFE_X1, 452], radius=18, fill=(8, 14, 24, 210), outline=(0, 229, 255, 160), width=2)
    # Tag pill
    d.rounded_rectangle([SAFE_X0 + 18, 292, SAFE_X0 + 382, 326], radius=8, fill=(0, 229, 255, 45), outline=(0, 229, 255, 200), width=1)
    d.text((SAFE_X0 + 30, 298), "ON-DEVICE AI · MAVIC MINI", font=fonts["tag"], fill=(120, 245, 255, 255))

    lines = wrap_text(d, hook, fonts["hook"], hero_w - 36)[:2]
    ty = 336
    for ln in lines:
        d.text((SAFE_X0 + 20, ty), ln, font=fonts["hook"], fill=(248, 252, 255, 255))
        ty += 46

    # Hero frame crisp cyan HUD corners
    x0, y0, x1, y1 = SAFE_X0, hero_y0, SAFE_X0 + hero_w, hero_y0 + hero_h
    d.rectangle([x0, y0, x1, y1], outline=(0, 229, 255, 110), width=2)
    clen = 26
    for cx, cy, dx, dy in [(x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1)]:
        d.line([(cx, cy), (cx + dx * clen, cy)], fill=(0, 240, 255, 255), width=4)
        d.line([(cx, cy), (cx, cy + dy * clen)], fill=(0, 240, 255, 255), width=4)

    # Bottom HUD telemetry panel (strictly inside safe zone Y <= 1240!)
    hy0 = hero_y0 + hero_h + 18
    hy1 = min(SAFE_Y1, hy0 + 215)
    d.rounded_rectangle([SAFE_X0, hy0, SAFE_X1, hy1], radius=18, fill=(8, 14, 24, 220), outline=(0, 229, 255, 150), width=2)

    mode = sample["mode"] if sample else "POLICY V2"
    alt = sample["alt"] if sample else 2.1
    sf = sample["sf"] if sample else 0.72
    batt = sample["batt"] if sample else 95
    gimbal = sample["gimbal"] if sample else -12.0
    shield = "SHIELD ACTIVE" if (sample and sample.get("why")) else "PATH CLEAR"
    shield_col = (255, 196, 61, 255) if (sample and sample.get("why")) else (64, 245, 155, 255)

    # Row 1: status pills + timer
    d.text((SAFE_X0 + 20, hy0 + 16), f"MODE: {mode}", font=fonts["mono_lg"], fill=(0, 235, 255, 255))
    d.text((SAFE_X0 + 340, hy0 + 16), "KILL-SWITCH: ARMED", font=fonts["mono_lg"], fill=(64, 245, 155, 255))
    d.text((SAFE_X1 - 125, hy0 + 20), f"T+{sec:04.1f}s", font=fonts["mono"], fill=(135, 175, 210, 255))

    # Row 2: metrics
    d.text((SAFE_X0 + 20, hy0 + 58), f"ALT {alt:4.1f}m   FWD {sf:4.2f} m/s   GIMBAL {gimbal:5.1f}deg   BATT {batt}%", font=fonts["mono"], fill=(225, 238, 250, 255))

    # Row 3: forward-only clamp bar + shield status
    bar_x0, bar_y0, bar_w, bar_h = SAFE_X0 + 20, hy0 + 102, 400, 22
    d.rounded_rectangle([bar_x0, bar_y0, bar_x0 + bar_w, bar_y0 + bar_h], radius=6, fill=(25, 38, 56, 255), outline=(80, 120, 160, 180), width=1)
    fill_w = int(bar_w * min(1.0, max(0.06, sf / 1.0)))
    d.rounded_rectangle([bar_x0, bar_y0, bar_x0 + fill_w, bar_y0 + bar_h], radius=6, fill=(0, 229, 255, 230))
    d.text((bar_x0 + bar_w + 18, bar_y0 - 2), f"vx>=0 CLAMP · {shield}", font=fonts["mono"], fill=shield_col)

    # Row 4: subtitle / specs (full width, zero overlap)
    d.text((SAFE_X0 + 20, hy0 + 146), sub, font=fonts["sub"], fill=(175, 200, 225, 255))

    out = Image.alpha_composite(img, overlay).convert("RGB")
    return cv2.cvtColor(np.array(out), cv2.COLOR_RGB2BGR)


def main():
    ap = argparse.ArgumentParser(description="Render 9:16 IG Reels Telemetry HUD video")
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--flight", type=Path, default=None)
    ap.add_argument("--hook", default="Teaching a $300 Mavic Mini to dodge trees")
    ap.add_argument("--sub", default="115 KB ONNX · 1 ms infer · 43 ms kill-switch · 0 obstacle sensors")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cover-out", type=Path, default=None, help="Optional 4:5 (1080x1350) carousel/reel cover PNG")
    ap.add_argument("--max-sec", type=float, default=15.0)
    args = ap.parse_args()

    ffmpeg = find_ffmpeg()
    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video: {args.video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    max_frames = int(fps * args.max_sec)
    samples = load_flight_samples(args.flight)
    fonts = {
        "hook": load_font(38, mono=False),
        "tag": load_font(20, mono=True),
        "sub": load_font(22, mono=False),
        "mono_lg": load_font(26, mono=True),
        "mono": load_font(22, mono=True),
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        ffmpeg, "-y",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", f"{fps:.3f}", "-i", "-",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart",
        str(args.out),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    cover_saved = False
    n = 0
    s_idx = 0
    try:
        while n < max_frames:
            ok, frame = cap.read()
            if not ok:
                break
            sec = n / fps
            sample = None
            if samples:
                while s_idx + 1 < len(samples) and samples[s_idx + 1]["sec"] <= sec:
                    s_idx += 1
                sample = samples[s_idx]
            rendered = draw_hud_frame(frame, args.hook, args.sub, sample, sec, fonts)
            proc.stdin.write(rendered.tobytes())
            if args.cover_out and not cover_saved and n >= min(30, max_frames // 3):
                # 4:5 carousel cover (1080x1350) cropped around the safe-zone core
                cover = rendered[220:1570, 0:1080]
                args.cover_out.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.cover_out), cover)
                cover_saved = True
            n += 1
    finally:
        cap.release()
        proc.stdin.close()
        err = proc.stderr.read().decode("utf-8", errors="replace")
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg failed ({rc}): {err[-500:]}")
    print(f"RENDER_OK frames={n} fps={fps:.1f} out={args.out} ({args.out.stat().st_size // 1024} KB)")
    if args.cover_out and cover_saved:
        print(f"COVER_OK out={args.cover_out} (1080x1350 4:5)")


if __name__ == "__main__":
    main()
