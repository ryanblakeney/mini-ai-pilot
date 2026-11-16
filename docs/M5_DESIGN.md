# M5 design — the memory grid on the Fold 7 (phone port split + contracts)

Design: Rook worker, 2026-11-16 (card t_8cf44382). Companion: `MAP1_GUIDE.md` (the step-by-step
Ryan codes from). Target fixed by `NORTH_STAR_AUTONOMY.md` §2 + §4; MAP-1 card `t_98e91d04`.
No code decisions here are invented on the fly: every constant below is the one the guide and the
tests use.

## 1. Where the work runs

| Piece | Where | Why |
|---|---|---|
| Pose fusion (GPS/alt/attitude -> local NED) | **Fold 7** | telemetry already lands on the phone (DJI SDK / SimLink); trivial math |
| Depth inference (DA-v2-Small int8) | **Fold 7** | already bundled in the app (0.2.0+); north star budget <= 150 ms/frame |
| Memory grid update / query / decay / prune | **Fold 7** | <= 20 ms/update budget; must survive a link drop to the laptop |
| Safety, pilot, waypoint/follow goals | **Fold 7** | already phone-side (SAFE-1, Pilot.kt) |
| Grid tests, replay validation, PLY visualisation, threshold tuning | **laptop (sable)** | dev loop only; nothing in the flight path needs a laptop |
| Heavy/global mapping (future, offline) | laptop | COLMAP pipeline from M2 is offline-only; never in the loop |

Decision: **everything autonomous stays on the phone** (north star §2: "everything runs on the
Fold 7, the Mini is the body"). The laptop is a workbench, not a dependency. No new runtime
libraries: own dense ring-buffer grid (below). Bonxai (github.com/facontidavide/Bonxai —
corrected link; reference only) is the sparse-block design we do NOT need at this size:
a dense 120x120x40 window is 0.6 MB and simpler. No ROS, no JNI/native deps. Research basis:
`RESEARCH_VETTING_20261116.md` s2/s10.

## 2. S4 status (honesty box)

Fold 7 latency/heat numbers are **not measured yet** — S4 card `t_7878d063` waits for a 10-min
Ryan session in FC-sim; the app (0.13.0+) already logs `[perf]` lines (depth ms, vision fps,
thermal) to the :8233 sink. Until then the design uses the north-star budgets: depth <= 150 ms,
map update <= 20 ms, plan <= 30 ms, and 64x36 rays (~2.3k) as the raycast workload. Rough JVM
math: ~2.3k rays x ~40 visited voxels ~ 1e5 map ops/frame — should fit 20 ms in Kotlin with a
primitive long-keyed map; the perf test on the laptop is a proxy (median < 25 ms), the real
<= 20 ms bar is measured in phone shadow mode later (MAP-2 scope, not MAP-1).

## 3. World frame and pose contract

- **World frame**: local NED metres. Origin = first valid fix after arming (home). x = north,
  y = east, z = **down** (matches AirSim, the physics twin, `Geo.northEast`, and `Telemetry`
  velN/velE/velD). `GridPose(tMs, north, east, down, yawDeg, camPitchDeg)`.
- **Source on the Mini**: `Telemetry.lat/lon` -> metres via `Geo.northEast(homeLat, homeLon, ...)`,
  `down = -(altM - homeAlt)`, `yawDeg = yaw`, `camPitchDeg = gimbalPitch` (DJI gimbal is
  roll/pitch-stabilised, pitch-only, so camera roll ~ 0). Telemetry rate measured from Ryan's
  2026-11-15 flight logs: ~5 Hz (~205 ms spacing) — design for a pose per depth frame, not 10 Hz.
- **Invalid poses** (DJI reports NaN without a fix): `GridPose.valid == false`; `update` must
  ignore them (no crash, no writes).

## 4. Camera contract

Pinhole `fx, fy, cx, cy` carried by `DepthFrame`. Until S5 calibrates the real Mini (CAMERA_PARITY
open item), use the parity numbers: hFOV 73.7 deg -> at width W, `fx = fy = (W/2)/tan(36.85deg)`
(square pixels), `cx = W/2`, `cy = H/2`. Sim fixtures carry their own intrinsics (the M2 capture
used FOV 90 -> fx=fy=W/2).
Ray direction (world NED): with yaw psi (deg, clockwise from north) and camera pitch beta
(deg, negative = down), camera forward `f = (cos psi cos b, sin psi cos b, -sin b)`, right
`r = (-sin psi, cos psi, 0)`, camera-down `d = f x r`; pixel (col,row) ray `normalize(u*r + v*d + f)`
with `u = (col+0.5-cx)/fx`, `v = (row+0.5-cy)/fy`. Subsample: ray i samples column
`min(W-1, floor((i+0.5)*W/raysX))`, rows likewise; `raysX x raysY = 64 x 36`.

## 5. Grid contract (the numbers the tests assert — v2, OctoMap-based)

Research basis 2026-11-16 (`RESEARCH_VETTING_20261116.md` s2, s10): OctoMap sensor model
(Wurm et al. 2010), Amanatides-Woo voxel traversal (1987), dense rolling/ring buffers
(Usenko et al. 2017 ROG-Map).

- **Storage: dense ring window** `ringX x ringY x ringZ = 120x120x40` cells @ 0.25 m =
  30x30x10 m around the drone, ~0.6 MB as one quantised log-odds byte per cell. Slot =
  `(cell - origin) mod ringSize` per axis (correct for negatives; `query` refuses
  out-of-window points to defeat torus aliasing). Origin = current pose cell; moving the
  drone copies nothing — the window rolls and old far cells are overwritten. (At this size
  the dense ring is simpler than Bonxai-style sparse blocks; Bonxai stays a reference.)
- **Sensor model (OctoMap)**: `P(hit)=0.7` -> `lHit = ln(0.7/0.3) = +0.847`;
  `P(miss)=0.4` -> `lFree = ln(0.4/0.6) = -0.405`; clamp to probability 0.1192..0.971 =
  log-odds `[-2.0, +3.51]`. **OCCUPIED at p > 0.5 ⇔ l > 0**, **FREE at p ≤ 0.4 ⇔ l ≤ -0.405**;
  everything else UNKNOWN (absent, undecided, or decayed below the evidence cutoff).
- **Decay toward UNKNOWN, never toward the opposite state**: `l_eff = l * exp(-age/tau)`,
  `tau = 25 s`; multiplicative decay crosses zero only asymptotically, and once
  `|l_eff| < decayCutoff (0.35)` the cell reads UNKNOWN — a single hit fades to UNKNOWN in
  ~one tau (North Star 20-30 s). On write: decay first (`l = l_eff(now) + delta`), clamp,
  `lastSeen = now`. `prune(pose)` resets cells below the cutoff (frees ring slots) and counts.
- **Insertion is confidence-gated**: each depth pixel carries `conf` in `[0,1]`;
  `conf < minConf (0.3)` -> the ray writes NOTHING (no free, no hit). **Tracked persons are
  masked out before insertion** (`DepthFrame.maskBox` zeroes conf over each live detection
  bbox) so people never map as walls and the space behind them stays UNKNOWN, not false-free.
  Raycast also skips `d < minRay (0.4 m)`.
- **Raycast per frame** (in `update`): skip invalid pose; move ring origin to the pose cell;
  for each of 64x36 rays walk with **Amanatides-Woo DDA** (face-connected, no corner skips):
  no return -> FREE to the **15 m ray cap**; finite `minRay <= d <= 15` -> FREE along (hit
  cell exclusive) + OCCUPIED delta at the hit cell; `d > 15` -> FREE to the cap only. The
  cap matches the ±15 m half-window of the ring (30 m cube).
- `toPly(path)`: one point per OCCUPIED cell centre (debug view / Ryan's visual check).
- **Unknown is not free** (north star rule 1) — that rule is the planner's job; MAP-1 only
  has to answer truthfully.

## 6. What MAP-1 consumes and produces

- **In**: `GridPose` + `DepthFrame` (metric metres; tests feed analytic or sim-GT depth; the
  live model output feeds the same type later — metric-scale depth is DEPTH-2's problem, not
  MAP-1's; MAP-1 treats the depth image as given).
- **Out**: `query(n,e,d) -> CellState` + `occupiedCount()` + `toPly`. The 3-D planner (N3/PLAN-3D)
  will read the same interface. No path planning lives here.

## 7. Deliverable rule

Ryan writes the core (his learning goal). This card ships: this design note, `MAP1_GUIDE.md`
(steps, each with a named test), typed stubs + `MemoryGrid` interface in
`app/src/main/java/com/ryan/dronerelay/pilot/map/` (pure Kotlin — **no `android.*` imports**;
PILOT-CORE `t_732d48b6` moves this package into the pure-Kotlin pilot module unchanged),
failing JUnit tests `Map1Step*Test` in
`app/src/test/java/com/ryan/dronerelay/pilot/map/`, and two private replay fixtures (analytic
room + M2 sim capture subsampled to 64x36). Repo stays local: branch, commit, never push;
fixtures and flight data never published.
