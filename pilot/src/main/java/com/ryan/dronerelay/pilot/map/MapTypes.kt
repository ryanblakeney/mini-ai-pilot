package com.ryan.dronerelay.pilot.map

// MAP-1 spike contracts (v2) — see docs/MAP1_GUIDE.md and docs/M5_DESIGN.md §1/§5
// (OctoMap sensor model, Wurm et al. 2010; dense ring window, Usenko et al. 2017;
// Amanatides-Woo traversal 1987 — RESEARCH_VETTING_20261116 s2/s10).
// Do not change these signatures: the Map1Step*Test suite compiles against them.

/**
 * Drone pose in the local NED world frame (metres, origin = home fix).
 * x = north, y = east, z = down (down is POSITIVE downward). `yawDeg` is clockwise from
 * north; `camPitchDeg` is camera pitch where NEGATIVE means looking down (M5_DESIGN §3-§4).
 */
data class GridPose(val tMs: Long, val north: Float, val east: Float, val down: Float, val yawDeg: Float, val camPitchDeg: Float) {
    val valid: Boolean get() = north.isFinite() && east.isFinite() && down.isFinite() && yawDeg.isFinite() && camPitchDeg.isFinite()
}

/**
 * Metric depth image in metres (row-major `meters[row * width + col]`), with the pinhole
 * intrinsics that produced it (M5_DESIGN §4). Non-finite values mean "no return" (sky).
 *
 * Optional per-pixel confidence in `0..1` (M5_DESIGN §5): a ray whose sampled pixel has
 * `conf < cfg.minConf` inserts NOTHING (no free, no hit). `maskBox` zeroes the confidence
 * over an inclusive rectangle — the app calls it for every live person bbox before insertion
 * so tracked people never map as walls and the space behind them stays UNKNOWN, not false-free.
 */
class DepthFrame(val tMs: Long, val width: Int, val height: Int, val fx: Float, val fy: Float, val cx: Float, val cy: Float, val meters: FloatArray, var conf: FloatArray? = null) {
    fun at(row: Int, col: Int): Float = meters[row * width + col]

    /** Confidence at (row, col); a null array means "everything trusted" (1.0). */
    fun confAt(row: Int, col: Int): Float = conf?.get(row * width + col) ?: 1f

    /** Zero the confidence over the inclusive pixel rectangle, lazily allocating an all-ones array. */
    fun maskBox(row0: Int, col0: Int, row1: Int, col1: Int) {
        val c = conf ?: FloatArray(width * height) { 1f }.also { conf = it }
        for (row in row0..row1) for (col in col0..col1) c[row * width + col] = 0f
    }
}

/** Three-state view of a voxel. UNKNOWN includes "never seen" — unknown is NOT free (M5_DESIGN §5). */
enum class CellState { UNKNOWN, FREE, OCCUPIED }

/**
 * All grid constants; the defaults are the ones MAP1_GUIDE.md and the step tests assume (§5).
 * v2: OctoMap log-odds sensor model + the dense 120x120x40 ring window (30x30x10 m @ 0.25 m).
 * The old world `radius` field is GONE — reach is the ring half-window (ringX/2 cells) and the
 * 15 m ray cap; forgetting is the decay cutoff, not a radius prune.
 */
data class GridConfig(
    val cell: Float = 0.25f,
    val ringX: Int = 120,                      // 30 m window, north axis
    val ringY: Int = 120,                      // 30 m window, east axis
    val ringZ: Int = 40,                       // 10 m window, down axis
    val lHit: Float = 0.8473f,                 // ln(0.7/0.3)  — P(hit) = 0.7
    val lFree: Float = -0.4055f,               // ln(0.4/0.6)  — P(miss) = 0.4
    val lMin: Float = -2.0f,                   // clamp at p = 0.1192
    val lMax: Float = 3.51f,                   // clamp at p = 0.971
    val occAt: Float = 0.0f,                   // OCCUPIED at l > 0  ⇔ p > 0.5
    val freeAt: Float = -0.4055f,              // FREE at l <= -0.4055 ⇔ p <= 0.4 (one miss exactly)
    val decayTauMs: Long = 25_000L,            // multiplicative decay toward UNKNOWN, never across the line
    val decayCutoff: Float = 0.35f,            // |l_eff| < 0.35 -> UNKNOWN (no live evidence either way)
    val maxRayM: Float = 15f,                  // ray cap = ring half-window (±15 m of the ±30 m cube)
    val minRayM: Float = 0.4f,                 // near-plane junk: trust nothing below this
    val minConf: Float = 0.3f,                 // conf gate: a pixel below this inserts nothing at all
    val raysX: Int = 64,
    val raysY: Int = 36,
    // ---- INT-1 live-map options (0.14.0-field). Every default below reproduces the old behaviour exactly. ----
    /** Free-space carving stops here; a longer return only marks its END cell (cost no longer grows with range). Default = off. */
    val farStartM: Float = Float.MAX_VALUE,
    /** Beyond [farStartM] only every n-th ray (checkerboard) is cast: coarser far sampling. 1 = all rays. */
    val farRayStride: Int = 1,
    /** A cell becomes OCCUPIED only after this many hits from DIFFERENT updates within [hitWindowMs] (phantom-cell filter). 1 = off. */
    val minHits: Int = 1,
    val hitWindowMs: Long = 1000L,
    /** Ground-plane filter (needs [RollingGrid.setGroundDown]): a hit whose end point is at/below `ground - (groundBandM + groundBandPerM * range)` is ground, not an obstacle. */
    val groundBandM: Float = 0.4f,
    val groundBandPerM: Float = 0.04f
) {
    companion object {
        /**
         * The phone's live map: 40 m reach (ring +-40 m N/E, +-30 m vertical), 15 m of free-space carving then end-cell-only
         * hits on every second ray (keeps the update under the 20 ms budget), hits need 2 frames within 1 s.
         */
        fun live() = GridConfig(ringX = 320, ringY = 320, ringZ = 240, maxRayM = 40f, farStartM = 15f, farRayStride = 2, minHits = 2, hitWindowMs = 1000L)
    }
}

/**
 * The rolling, forgetting 3-D memory grid (MAP-1). Ryan implements it in `RollingGrid.kt`;
 * each behaviour lands with its step in docs/MAP1_GUIDE.md (steps 3, 4, 4b, 6, 7, 9).
 *
 * State rule (v2, OctoMap + decay cutoff): absent -> UNKNOWN; otherwise
 * `eff = stored * exp(-age/decayTauMs)` and
 * - `|eff| < decayCutoff` -> UNKNOWN   (decayed below the live-evidence cutoff)
 * - `eff > occAt`          -> OCCUPIED
 * - `eff <= freeAt`        -> FREE
 * - else                   -> UNKNOWN   (seen but undecided)
 *
 * `query` (world point) additionally returns UNKNOWN before the first `update()` (no ring
 * origin yet) and for points more than ringSize/2 cells from the origin — the torus-aliasing
 * guard for the dense ring window (step 4b).
 */
interface MemoryGrid {
    val cfg: GridConfig
    fun updateCell(key: Long, delta: Float, nowMs: Long)
    fun queryCell(key: Long, nowMs: Long): CellState
    fun update(pose: GridPose, depth: DepthFrame)
    fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState
    fun prune(pose: GridPose): Int
    fun occupiedCount(nowMs: Long): Int
    fun toPly(path: String, nowMs: Long)
}
