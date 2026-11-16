# MAP-1 guide — a rolling 3-D memory the drone can trust

You build the core; the stubs and the tests are already in the repo on branch **`map1-spike`**
(`~/projects/dji-relay`, package `com.ryan.dronerelay.pilot.map` — pure Kotlin, no `android.*`
imports; PILOT-CORE later moves this package into the pilot module as-is). Each step ends when
its named test goes green. Design rationale lives in `M5_DESIGN.md` next to this file — read its
§3–§5 once before step 5.

The picture: the Mini's camera gives a metric depth image; the drone's telemetry gives its pose;
you fuse both into a robot-centred, forgetful 3-D grid — free / occupied / UNKNOWN — so a
planner can later ask "is the space between me and that waypoint known-empty?"

**Pass bar (MAP-1 card):** on a replay of a recorded flight, walls land where they are (within
a cell), empty stays empty, and one grid update costs <= 20 ms on the Fold 7 (you measure the
phone later; the laptop perf test is only a proxy).

## Setup

```bash
cd ~/projects/dji-relay
git checkout map1-spike        # the spike branch; never push, never touch app_key.env
# run one step's tests (step number as a glob):
./build.sh :app:testDebugUnitTest --tests 'com.ryan.dronerelay.pilot.map.Map1Step2KeysTest'
# everything:
./build.sh :app:testDebugUnitTest --tests 'com.ryan.dronerelay.pilot.map.*'
```

Files you own (all in `app/src/main/java/com/ryan/dronerelay/pilot/map/`):

| File | You add | Steps |
|---|---|---|
| `VoxelKeys.kt` | cell index / key pack+unpack / centre | 2 |
| `RollingGrid.kt` | store, log-odds, query, decay, prune, rays integration, PLY | 3, 4, 6, 7, 9 |
| `CameraRays.kt` | depth pixel -> world ray directions | 5 |

Already provided — **do not change signatures** (the tests compile against them): `MapTypes.kt`
(`GridPose`, `DepthFrame`, `CellState`, `GridConfig`, `MemoryGrid`). Test helpers you may
read but need not touch: `Map1Fixtures.kt`, the `Map1Step*Test` files.

Default `GridConfig` (the tests assume these): cell 0.25 m, radius 30 m, `lHit=+0.85`,
`lFree=-0.35`, clamp `[-2, +3]`, OCCUPIED at `l>=+1.0`, FREE at `l<=-0.5`, decay
`tau=25 s`, rays 64x36, `minRay=0.4 m`, `maxRay=30 m`.

---

## Step 1 — meet the types (already passes)

Nothing to code. Run everything:

```bash
./build.sh :app:testDebugUnitTest --tests 'com.ryan.dronerelay.pilot.map.*'
```

`Map1Step1SanityTest` must be green (fixtures load, a synthetic wall exists) and every other
step test must fail with a `TODO("MAP-1 step N ...")` message. That red wall is your scoreboard.

**Done when:** Step1 green, Step2–8 red on TODO.

## Step 2 — voxel keys (`VoxelKeys.kt`)

World point -> cell index per axis, three cell indices -> one `Long`, and back to the cell centre.

```kotlin
fun cellIndex(cfg: GridConfig, v: Float): Int          // floor(v / cfg.cell), works for negatives
fun keyOf(cfg: GridConfig, n: Float, e: Float, d: Float): Long
fun centerOf(cfg: GridConfig, key: Long): FloatArray   // [n, e, d] centre of that cell
```

Hint — pack with a bias so negative indices stay ordered after shifting:
`key = ((a + B).toLong() shl 42) or ((b + B).toLong() shl 21) or (c + B)` with `B = 1 shl 20`
(21 bits/axis). `Math.floor(v / cfg.cell).toInt()` is the one-line cell index.
`centerOf` = `(index + 0.5f) * cfg.cell` per axis, unpacking with the inverse shifts.

**Test:** `Map1Step2KeysTest` — floor across zero, distinct keys for neighbours, key round-trip
through centre, far cells collide with nothing.

**Done when:** Step2 green.

## Step 3 — log-odds store (`RollingGrid.kt`, no time yet)

Two parallel structures keyed by the Step-2 `Long`: log-odds value and last-seen time.
Start with plain `HashMap<Long, Float>` / `HashMap<Long, Long>` — the perf step is where you
may replace them.

Implement `updateCell(key, delta, nowMs)` and `queryCell(key, nowMs)` (+ the `cfg` property):

```kotlin
l = decay(stored, lastSeen, nowMs) + delta   // decay = stored * exp(-age/tau), tau = cfg.decayTauMs
l = l.coerceIn(cfg.lMin, cfg.lMax)
state: absent -> UNKNOWN; l >= cfg.occAt -> OCCUPIED; l <= cfg.freeAt -> FREE; else UNKNOWN
```

`updateCell` stores the decayed-and-updated value and `lastSeen = nowMs`. `queryCell` does NOT
mutate: it computes the effective value from `nowMs`. Everything in between the thresholds is
UNKNOWN — "observed but undecided" is not free and not occupied.

**Test:** `Map1Step3StoreTest` — clamps at both ends, 3 hits to cross OCCUPIED (0.85 x 3 > 1.0
after the first two decay away at the same fake time — same time = no decay), 2 frees cross
FREE, a single hit sits in UNKNOWN, absent stays UNKNOWN.

**Done when:** Step3 green.

## Step 4 — time and forgetting (decay + prune + world query)

Decay formula you wrote in step 3 is the whole trick: an occupied voxel whose last observation
ages by `tau = 25 s` has `l_eff = l / e`, under the OCCUPIED threshold again -> memory of a
moved scene fades in ~25 s (north star 20–30 s).

Add to `RollingGrid`:

```kotlin
fun query(n, e, d, nowMs): CellState            // world point -> keyOf -> queryCell
fun prune(pose: GridPose): Int                  // clock = pose.tMs
fun occupiedCount(nowMs: Long): Int
```

`prune` drops (and counts) voxels whose centre is farther than `cfg.radius` from the pose, and
voxels with `|l_eff| < 0.05` (fully faded — don't leak memory over a long flight).
`queryCell`/`query`/`occupiedCount` are all read-only views through the decay.

**Test:** `Map1Step4RollingTest` — fake clock: +tau -> occupied decays to UNKNOWN, +tau/2 still
OCCUPIED; a voxel at 35 m from pose is pruned, one at 25 m survives; `query` agrees with
`queryCell` at the cell centre; `occupiedCount` tracks decay.

**Done when:** Step4 green.

## Step 5 — depth pixels -> world rays (`CameraRays.kt`)

Subsample the depth frame to `raysX x raysY` rays and return unit direction vectors in the
world NED frame, row-major, `FloatArray(3 * raysX * raysY)`:

```kotlin
fun directions(pose: GridPose, frame: DepthFrame, cfg: GridConfig): FloatArray
```

Exact convention (M5_DESIGN §4): pixel ray in camera frame is `(u, v, 1)` with
`u = (col + 0.5 - cx) / fx`, `v = (row + 0.5 - cy) / fy`; the sampled column of ray i is
`min(W-1, ((i + 0.5) * W / raysX).toInt())`, rows likewise. Camera basis in world:
`f = (cos(psi)cos(b), sin(psi)cos(b), -sin(b))`, `r = (-sin(psi), cos(psi), 0)`, `d = f x r`
(psi = yaw deg clockwise from north, b = camPitchDeg, **negative = looking down**);
direction = `normalize(u*r + v*d + f)`.

Sanity by hand: yaw 0 / pitch 0 centre ray = `(1,0,0)` (north); yaw 90 = `(0,1,0)`;
pitch -90 = `(0,0,1)` (straight down).

**Test:** `Map1Step5RaysTest` — those three hand cases, count and normalisation, corner pixels
fan outward, subsample mapping on a 128x72 frame at rays 64x36 (ray i samples col `2i`).

**Done when:** Step5 green.

## Step 6 — one frame, one pose: `update()`

Put 5 + 3 together. For a frame: skip if `!pose.valid`. For each ray, read metres `d` at its
sampled pixel and march from the pose position along the direction with step `cfg.cell / 2`
(0.125 m):

- `d` non-finite or `<= 0` (sky / no return): FREE along the ray up to `cfg.maxRay`.
- `d < cfg.minRay` (near-plane junk): skip this ray entirely — trust nothing.
- `cfg.minRay <= d <= cfg.maxRay`: FREE along up to `d` (exclusive of the hit cell), OCCUPIED
  delta at the cell containing `origin + d * dir`.
- `d > cfg.maxRay`: FREE along up to `maxRay` (memory ends there).

Each ray marks a cell at most once (track last-visited cell index and skip repeats). FREE
cells get `updateCell(key, cfg.lFree, t)`, hits `updateCell(key, cfg.lHit, t)`; `t = pose.tMs`.

**Test:** `Map1Step6RayCastTest` — synthetic single wall frame: a column of OCCUPIED at the
right range, FREE before it, UNKNOWN far behind it; sky frame marks FREE to maxRay only;
all-near-zero frame marks nothing; NaN pose leaves the grid untouched.

**Done when:** Step6 green.

## Step 7 — replay a flight: the walls must be where they are

Fixture (private, generated from an analytic sim scene — see `tools/map1/make_fixtures.py`):
a 60-frame 5 Hz flight in a room. Remember **down is positive downward**: the floor is at
`down=0`, everything above it is negative down. Scene: floor `down[0..0.3]`, north wall at
`n=6`, east wall at `e=10`, a box `n[3..3.5] x e[2..2.5] x down[-1..0]` (1 m tall). The drone
hovers 1.5 m up `(n=0, e=0, down=-1.5)` facing north (`camPitchDeg=0`), flies forward to
`n=4.5`, holds, yaws 90 deg, hovers. Depth is 64x36 metric with the parity camera
(hFOV 73.7 deg). Loaded by `Map1Fixtures.loadSynthetic()`.

There is nothing new to add to the grid for this step — the test drives your step-6 `update`
over every frame and then audits the world. It will likely need small fixes to your march/mark
logic; that is the point.

**Test:** `Map1Step7ReplayTest` — after replay (clock = last frame time): >= 85 % of the
north-wall cells the flight actually saw read OCCUPIED; >= 60 % of the floor cells under the
flight line read OCCUPIED; the corridor band between drone start and the wall (down band
-1.75..-1.25 — camera height, east within +-0.5 m, n 1..5.25) has >= 80 % FREE and **zero**
OCCUPIED;
no OCCUPIED voxel more than 2 cells off a real surface; everything within 30 m of some pose.
Also: `Map1Step7bM2ReplayTest` replays the recorded M2 sim flight (47 GT-depth frames + poses,
subsampled to 64x36) — soft bar: no crash, thousands of occupied voxels, all inside the radius;
run with `-Dmap1.dumpPly=/tmp/m2.ply` to eyeball it in MeshLab (optional, fun).

**Done when:** Step7 green. (This is the heart of MAP-1.)

## Step 8 — it must fit the budget

Same synthetic replay, fresh grid, warm up 10 frames then time 100 updates with
`System.nanoTime()`. JVM proxy bar: **median < 25 ms** on this server (the real bar is <= 20 ms
on the Fold 7 — you measure that later in shadow mode, not today).

Optimisation ladder if it's slow, in order (only take what you need):
1. stop allocating per ray (reuse a direction array / index triples),
2. primitive map: one open-addressed `LongFloatMap` you write (~60 lines: linear probing,
   power-of-two table, 0-key reserved via a sentinel or used[] bitmap) replacing the boxed
   HashMaps — decay times can ride a parallel `LongLongMap` or a `Float` seconds-since-epoch
   value,
3. early-out: don't march past the radius,
4. subsample to 48x27 by config if needed (tests stay at 64x36).

**Test:** `Map1Step8PerfTest`.

**Done when:** Step8 green with median comfortably under 25 ms and no per-frame garbage in
`update()` (a frame should not allocate proportional to 64x36).

## Step 9 — watch it fill in on the phone (no test; only after 1–8)

1. `toPly(path, nowMs)`: one point per OCCUPIED centre + a `+Z up` flip — MeshLab / CloudCompare
   opens it; the Step-7b dump flag gives you the recorded-flight map.
2. Wire (later, after MAP-1 core is green and merged): in `MainActivity`'s telemetry callback
   build a `GridPose` (`Geo.northEast(homeLat, homeLon, ...)` for north/east,
   `down = -(altM - homeAlt)`, yaw, `camPitchDeg = gimbalPitch`) and feed it with the depth
   frame you already run for the HUD. Draw the grid as a top-down canvas overlay (occupied dots,
   free faint) in `Overlay.kt` style. Keep it display-only; the planner card (PLAN-3D) is what
   will act on it.

## Ground rules

- Only these three files are yours; if a test seems wrong, note it in the card and show me —
  don't edit the tests to pass.
- Everything stays local: `git add` your files only (the repo has unrelated dirty screenshots;
  leave them), commit on `map1-spike` (or your own `map1` branch off it), **no push**, and
  never touch `app_key.env`.
- Fixtures and replays are sim data — keep them out of anything public.
- Ask on the card `t_98e91d04` when stuck; the answers become comments for the next person.
