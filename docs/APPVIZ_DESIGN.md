# APP-VIZ design — "World view" toggle on the Fold 7

Card t_fd6d194c. Branch `wt/appviz` (from master 453a1e1). Design decided 2026-11-16 by the
worker (orchestrator); coding delegated. Nothing here pushes; merge to master only after
Ryan OKs the look.

## Decisions (locked — workers must not re-decide)

1. **Package**: `app/src/main/java/com/ryan/dronerelay/world/`. Display-only. Never imports
   `pilot/map` (Ryan's build) and nothing in the control path imports `world` except a one-way
   feed publish. Core classes (`FpvlogReader`, `WorldSnapshot`, `OrbitCam`, `VizColors`,
   `WorldScene`) are pure Kotlin + org.json only (same JSON style `Recorder.kt` already uses);
   View/GL classes are the android layer.
2. **Snapshot contract = fpvlog/1 frame shape** (`~/.hermes/plans/fpv-vision/viz/SPEC_fpvlog.md`,
   FROZEN v1.0). `WorldSnapshotProvider { fun snapshot(): WorldSnapshot? }` returns exactly what
   a `{"rec":"f"}` line describes (pose, vox i/f/u + origin + cell, paths, tgt). When Ryan's
   MAP-1 grid lands it implements this interface (the spec already says the grid writes the same
   lines). Replay and live use the identical type. Voxel world centre = `(idx + 0.5) * cell + o`.
3. **Two renderers, one scene**: `WorldScene` builds draw batches (cubes with colour, polylines,
   drone marker, target). `WorldRaster` (android Canvas, painter-sorted projected quads) renders
   the batches in JVM/Robolectric tests and produces the look mockups — this is the parity
   reference. `WorldGlView` (GLES 3.0 instanced cubes, one render thread, ≤ 20 fps cap) renders
   the same batches on the phone. No other 3-D libs.
4. **Look = VIZ-1 exactly** (`~/.hermes/plans/fpv-vision/viz/render_video.py`): near-black
   background (0.015,0.015,0.02); occupied cubes size cell*0.96 coloured by world-height ramp
   RAMP stops slate(0.20,0.30,0.48)@0 → (0.36,0.46,0.60)@0.35 → grey(0.55,0.55,0.58)@0.55 →
   tan(0.72,0.58,0.44)@0.75 →   terracotta(0.80,0.45,0.33)@1.0, h01 = height ABOVE ground: with NED z DOWN,
   h01 = (zMax - z) / (zMax - zMin) where zMin/zMax come from a slow-smoothed running min/max of
   occupied world z over the replay window. Unknown frontier: grey (0.42,0.42,0.45) box
   wireframe (no fill). Free: skip on phone (too noisy at 20 fps; desktop keeps faint dots).
   Drone white (0.96,0.96,0.96) + fading trail (tail (0.10,0.10,0.12) → white). Target muted
   red (0.78,0.36,0.30). Candidate fan thin grey (0.45,0.45,0.48), chosen thick bright green
   (0.15,0.90,0.35), backup orange (0.95,0.55,0.15). Ground grid (0.13,0.13,0.16). Point clouds:
   depth teal (0,0.75,0.75), GT white, parallax yellow (0.95,0.92,0.16), COLMAP blue.
5. **Size caps** (fpvlog size discipline, enforced in `WorldScene`): ≤ 4000 occupied cubes
   (uniform subsample beyond), ≤ 1500 unknown wireframes, ≤ 2000 points per cloud, ≤ 8 candidate
   paths, ≤ 32 pts/path, trail ≤ 60 poses.
6. **UI**: one new bottom-dock tile `World` (HudButton, follows HudZones — nothing touchable in
   the top strip/upper edges). OFF by default, NOT persisted across restarts. When ON:
   - inner/open Fold (832x750): horizontal split video | world, each half AspectFit-inside.
   - cover screen (960x411): world as a small overlay panel (≈ 38 % width) anchored bottom-left
     just above the dock (never under the remote grip).
   - Gestures on the world panel only: drag orbit yaw/pitch, pinch zoom (clamp 3–40 m radius),
     double-tap = chase-cam snap behind the drone (cam yaw follows body heading until the user
   orbits again).
7. **Safety (non-negotiable)**: the render thread only reads an AtomicReference slot
   (`WorldFeed.publish` is a plain set — producers never wait). No locks between world and
   pilot/safety/virtual-stick code. `WorldBudget` watchdog auto-turns the view OFF (toast +
   `[world] auto-off: reason` via Diag) when: median render > 5 ms over 30 frames, thermal
   status ≥ MODERATE (same source the 0.13.0 HUD alerts use), battery < 20 %, or pilot loop
   slip signal (same staleness source the existing perf lines use) crosses threshold.
   Toggling must never send a command (proven by test).
8. **Replay first**: bundled asset fixture `world_replay_sample.fpvlog.jsonl` (first ~40 frames
   of camo_long + one appended synthetic frame carrying paths c/ch/bk + tgt, built the way the
   VIZ-1 path render test did). `WorldReplayDriver` steps the fixture at the log's own t
   spacing (looping) to feed `WorldFeed` when no live grid exists.
9. **Perf evidence**: raster path measured on sable over 100 frames (proxy; median ms logged by
   a test and pasted to the card); GL path self-measures per frame and logs
   `[world] render med X ms` to the :8233 sink — Fold 7 number comes from Ryan's bench, we do
   not claim it before it is measured.

## Build order (each step commits on wt/appviz)

- **V1 core**: `WorldSnapshot`, `VizColors`, `FpvlogReader`, `WorldScene`, `OrbitCam` + JVM tests
  + fixture asset. Pure Kotlin (org.json ok). Tests green via
  `./build.sh :app:testDebugUnitTest --tests '*World*' --tests '*Fpvlog*'`.
- **V2 views**: `WorldRaster` (Canvas) + `WorldView`, `WorldRenderTest` Robolectric NATIVE at both
  Fold sizes writing `docs/screenshots/world_*.png` (pattern = `TacticalHudRenderTest`),
  `WorldGlView` (GLES3 instanced cubes + line strips), `WorldFeed`, `WorldBudget`.
- **V3 app**: `World` dock tile + split/overlay layout in `FlyHud`, gestures, replay driver wired
  behind a Settings switch (`World source: replay`), `WorldToggleSafetyTest` (no commands on
  toggle), `HudRenderTest` extended for the new tile, `./build.sh :app:assembleDebug`.
- **V4 evidence**: parity PNGs (phone raster frame vs `render_video.py` same frame, side by
  side), mockups attached to the card + Messenger, request review. NO master merge until OK.

## Pass criteria (card)
Replay renders correctly vs VIZ-1 laptop view of the same log; ≤ 5 ms/render measured (raster
proxy on sable now, GL self-measure on phone at bench — report honestly which); toggle test
green; Ryan OKs the look.
