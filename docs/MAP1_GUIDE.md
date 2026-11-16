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
| `VoxelKeys.kt` | cell index / key pack+unpack / centre, ring slot mapping | 2, 4b |
| `RollingGrid.kt` | store, log-odds, query, decay, prune, ray-walk update, PLY | 3, 4, 6, 7, 9 |
| `CameraRays.kt` | depth pixel -> world ray directions | 5 |

Already provided — **do not change signatures** (the tests compile against them): `MapTypes.kt`
(`GridPose`, `DepthFrame`, `CellState`, `GridConfig`, `MemoryGrid`). Test helpers you may
read but need not touch: `Map1Fixtures.kt`, the `Map1Step*Test` files.

Default `GridConfig` (the tests assume these — OctoMap sensor model, Wurm et al. 2010):
cell 0.25 m; dense ring window **120x120x40 cells = 30x30x10 m around the drone**
(`ringX/ringY/ringZ`); `P(hit)=0.7 -> lHit=+0.847`, `P(miss)=0.4 -> lFree=-0.405`;
clamped to probability 0.1192..0.971 = log-odds `lMin=-2.0 .. lMax=+3.51`;
OCCUPIED at `p>0.5` ⇔ `l > occAt(0)`, FREE at `p<=0.4` ⇔ `l <= freeAt(-0.405)`, everything
else UNKNOWN; decay `tau=25 s` multiplying toward UNKNOWN (never across the line);
evidence cutoff `|l_eff| < 0.35 -> UNKNOWN`; rays 64x36, `minRay=0.4 m`,
**ray cap `maxRay=15 m`**, `minConf=0.3` (below it a pixel inserts nothing at all).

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

## Step 3 — the OctoMap sensor store (`RollingGrid.kt`, no time yet)

Two parallel structures keyed by the Step-2 `Long`: log-odds value and last-seen time.
Start with plain `HashMap<Long, Float>` / `HashMap<Long, Long>` — the perf step is where you
may replace them. This is the classic OctoMap model (p_hit 0.7, p_miss 0.4, clamps 0.1192
/ 0.971) written in log-odds: one observation of a surface (p 0.7 > 0.5) makes a cell
OCCUPIED; one observation of emptiness (p 0.4) makes it FREE; repeats just push toward the
clamps.

Implement `updateCell(key, delta, nowMs)` and `queryCell(key, nowMs)` (+ the `cfg` property):

```kotlin
l = decay(stored, lastSeen, nowMs) + delta   // decay = stored * exp(-age/tau), tau = cfg.decayTauMs
l = l.coerceIn(cfg.lMin, cfg.lMax)
state: absent -> UNKNOWN
       |l_eff| < cfg.decayCutoff (0.35) -> UNKNOWN   // no live evidence either way
       l_eff > cfg.occAt  -> OCCUPIED                // p > 0.5
       l_eff <= cfg.freeAt -> FREE                  // p <= 0.4
       else -> UNKNOWN                               // seen but undecided
```

`updateCell` stores the decayed-and-updated value and `lastSeen = nowMs`. `queryCell` does NOT
mutate: it computes the effective value from `nowMs`. Note a single miss (-0.405) is exactly
`freeAt` (same constant) so it reads FREE; the cutoff band only swallows decayed remains.

**Test:** `Map1Step3StoreTest` — one hit -> OCCUPIED (0.847 > 0.5 odds-line), one miss ->
FREE, hit-after-miss still OCCUPIED (+0.847-0.405 > 0), absent UNKNOWN at any time, clamps
proven by saturation + timed decay (both ends: an unclamped sum would disagree with the
clamped one at the chosen query time), `queryCell` leaves the store unchanged.

**Done when:** Step3 green.

## Step 4 — time and forgetting (decay + prune + world query)

Decay is multiplicative toward zero, so a cell fades OCCUPIED -> UNKNOWN or FREE -> UNKNOWN —
it **never crosses toward the opposite state** (this is the "decay toward unknown, never
toward free" rule; the planner's UNKNOWN-is-not-free policy lives above this). One hit at
+0.847 fades below the 0.35 cutoff at about one `tau = 25 s` — remembered space goes stale
in the north-star 20-30 s window unless seen again.

Add to `RollingGrid`:

```kotlin
fun query(n, e, d, nowMs): CellState            // world point -> keyOf -> queryCell
fun prune(pose: GridPose): Int                  // clock = pose.tMs
fun occupiedCount(nowMs: Long): Int
```

`prune` resets (and counts) cells whose live evidence is gone: `|l_eff(now)| < cfg.decayCutoff`.
With the ring storage in step 4b this is what frees a slot for reuse.
`queryCell`/`query`/`occupiedCount` are all read-only views through the decay.
`query` must also answer UNKNOWN for any point outside the half-window around the
current origin (torus aliasing guard — step 4b).

**Test:** `Map1Step4RollingTest` — fake clock: one hit OCCUPIED at t0 and at tau/2, UNKNOWN at
tau (0.847/e=0.31 < 0.35); a fading OCCUPIED cell is never observed FREE at any sampled time
up to 4 tau (decay never crosses zero); a fading FREE cell is never observed OCCUPIED;
`prune` removes fully-faded cells and counts them (one faded + one live cell -> prune returns
1); `occupiedCount` tracks decay. The `query` view (origin + window guard) needs `update()`
to exist, so it is tested in Step 6 instead.

**Done when:** Step4 green.

## Step 4b — the dense ring slot map (`VoxelKeys.ringSlot`)

At 0.25 m a 30x30x10 m world is 120x120x40 = 576k cells — 0.6 MB as one byte of log-odds per
cell. Store the world in a fixed dense array addressed **modulo the ring dimensions**
(Usenko et al. 2017 ROG-Map trick; no copying when the drone moves — far-away cells simply
get overwritten when the window rolls over them):

```kotlin
fun ringSlot(cfg: GridConfig, cellIdx: IntArray, originIdx: IntArray): Long
// per axis: s = ((cell - origin) % N + N) % N   (correct for negatives!)
// flat slot: (sD * ringY + sE) * ringX + sN
```

`originIdx` is the cell of the current pose; `RollingGrid` keeps it updated on every
`update()`. Before the first `update()` there is no origin, so `query` answers UNKNOWN
everywhere (`queryCell` still works — it bypasses the origin). Aliasing is the accepted
trade-off: a world cell exactly `ringX` away from its witness maps to the same slot —
harmless while decay (25 s) is much faster than the drone crossing 30 m, and `query` refuses
out-of-window points.

**Test:** `Map1Step4bRingTest` — slots in `0 until ringX*ringY*ringZ`; negatives handled;
the 120 cells of a full window row map 1:1 to slots; two cells a full `ringX` apart share a
slot (documented alias); when the origin advances by 1 cell every window cell's slot shifts
by exactly one — deterministically, no copying.

**Done when:** Step4b green.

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

Put 5 + 3 together. For a frame: skip if `!pose.valid`. Update the ring origin to the pose
cell (step 4b). For each of the `raysX x raysY` rays read metres `d` and confidence `c` at
its sampled pixel, then walk the voxel lattice with the **Amanatides-Woo 3-D DDA** (the
classic fast voxel traversal, 1987):

```
for each axis: step = sign(dir), tDelta = cell / |dir|, tMax = first axis-plane crossing
loop: mark current cell; advance the axis with the smallest tMax (one new cell per step —
      face-connected, never corner-skips); stop when travelled distance > rayEnd
```

Rules per ray (`rayEnd = cfg.maxRayM`, the 15 m memory cap):

- `c < cfg.minConf` (or masked via `DepthFrame.maskBox`): **skip entirely** — write nothing,
  not even free. This is how tracked persons stay out of the map: the app masks every live
  person bbox in the depth frame before insertion, so a person never becomes a floating wall
  and — importantly — the space behind them stays UNKNOWN, not falsely free.
- `d` non-finite or `<= 0` (sky / no return): FREE along the walk up to `rayEnd`.
- `d < cfg.minRay` (near-plane junk): skip this ray entirely — trust nothing.
- `cfg.minRay <= d <= rayEnd`: FREE along up to `d` (exclusive of the hit cell), OCCUPIED
  delta at the cell containing `origin + d * dir`.
- `d > rayEnd`: FREE along up to `rayEnd` (memory ends there).

Each ray marks a cell at most once (DDA visits each cell once anyway). FREE cells get
`updateCell(key, cfg.lFree, t)`, hits `updateCell(key, cfg.lHit, t)`; `t = pose.tMs`.
Confidence arrives as the optional `DepthFrame.conf` array (null = everything trusted);
`maskBox(row0,col0,row1,col1)` zeroes confidence over a rect — it is provided, use it.

**Test:** `Map1Step6RayCastTest` — synthetic single wall frame: a column of OCCUPIED at the
right range, FREE before it, UNKNOWN far behind it; axis ray walks a gap-free contiguous run
of cells (no corner skips); sky frame marks FREE to the 15 m cap only and UNKNOWN beyond
(n free at 14.5, none at 15.5+); all-near-zero frame marks nothing; NaN pose leaves the grid
untouched; a person-shaped nearer patch (`d=5` blob in a `6.5` wall frame) becomes an
OCCUPIED ghost when unmasked and — after `maskBox` over it — inserts nothing at the 5 m band
while the wall behind still maps; a `conf` array with 0.05 over the patch behaves identically
(the gate is on confidence, masking is just how the app sets confidence to zero); and the
`query` view: UNKNOWN on a fresh grid before any `update()`, matching `queryCell` at cell
centres after one, UNKNOWN for points outside the ±15 m ring window (alias guard).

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
no OCCUPIED voxel more than 0.75 m off a real surface; everything within the 15 m ray cap
of some pose (the audit scans the whole reachable world and requires the scan to see every
voxel `occupiedCount` reports — nothing may hide).
Also: `Map1Step7bM2ReplayTest` replays the recorded M2 sim flight (47 GT-depth frames + poses,
subsampled to 64x36) — soft bar: no crash, at least 200 occupied voxels within the window
(rays cap at 15 m), all inside the ring window;
run with `-Dmap1.dumpPly=/tmp/m2.ply` to eyeball it in MeshLab (optional, fun).

**Done when:** Step7 green. (This is the heart of MAP-1.)

## Step 8 — it must fit the budget

Same synthetic replay, fresh grid, warm up 10 frames then time 100 updates with
`System.nanoTime()`. JVM proxy bar: **median < 25 ms** on this server (the real bar is <= 20 ms
on the Fold 7 — you measure that later in shadow mode, not today).

Optimisation ladder if it's slow, in order (only take what you need):
1. stop allocating per ray (reuse a direction array / index triples),
2. move the store into the dense ring from step 4b: one `ByteArray(ringX*ringY*ringZ)` of
   quantised log-odds (plus one parallel array for last-seen, e.g. seconds as Int) — zero
   hashing, zero copying on move, ~0.6 MB fixed,
3. early-out: stop the walk at the 15 m cap,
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
