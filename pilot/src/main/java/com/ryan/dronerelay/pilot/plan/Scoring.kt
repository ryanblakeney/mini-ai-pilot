package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * PLAN-3Da Layer-2 scoring terms (PLAN3DA_DECISIONS_20261116). Every term is a PURE function
 * so it can be unit-tested in isolation; PilotPlanner combines them with the PlanConfig weights
 * (all terms are "higher = better", weights never flip a sign).
 */

/** Horizontal distance between two world points (NED, metres). */
fun horizDist(a: RoutePoint, b: RoutePoint): Float =
    hypot((a.north - b.north).toDouble(), (a.east - b.east).toDouble()).toFloat()

/**
 * Progress: closed distance toward the carrot, normalised so MORE progress = HIGHER score.
 * (d_start - d_end) / max(d_start, 1) — in [-~1, 1]; a path that ends closer to the carrot
 * than it started is positive, moving away is negative.
 */
fun progress(path: List<RoutePoint>, from: RoutePoint, carrot: RoutePoint): Float {
    if (path.isEmpty()) return 0f
    val d0 = horizDist(from, carrot)
    val dEnd = horizDist(path.last(), carrot)
    return (d0 - dEnd) / max(d0, 1f)
}

/**
 * Clearance: at each sample probe left/right points sideM metres across the heading;
 * the score is the FRACTION of probes whose cell is FREE (UNKNOWN/OCCUPIED both fail).
 */
fun clearance(
    grid: GridView,
    path: List<RoutePoint>,
    headingDeg: Float,
    nowMs: Long,
    sideM: Float = 0.5f,
): Float {
    if (path.isEmpty()) return 0f
    val (lf, lr) = Geo.bodyToNe(0f, sideM, headingDeg)    // right probe offset in world
    val (rf, rr) = Geo.bodyToNe(0f, -sideM, headingDeg)   // left probe offset in world
    var free = 0
    var total = 0
    for (p in path) {
        total += 2
        if (grid.query(p.north + lf, p.east + lr, p.down, nowMs) == CellState.FREE) free++
        if (grid.query(p.north + rf, p.east + rr, p.down, nowMs) == CellState.FREE) free++
    }
    return if (total == 0) 0f else free.toFloat() / total.toFloat()
}

/**
 * Look-where-you-fly: 1.0 when the primitive does not slide sideways (or backward) toward a
 * cell that is not known-FREE; 0.0 (full penalty) when it does. A primitive with lateral body
 * motion probes the side it moves toward; a (hypothetical) backward primitive probes behind.
 */
fun lookWhereYouFly(
    spec: PrimitiveSpec,
    grid: GridView,
    from: RoutePoint,
    headingDeg: Float,
    nowMs: Long,
    sideM: Float = 0.5f,
): Float {
    val back = spec.fwd < 0f
    if (spec.right == 0f && !back) return 1f
    val (pn, pe) = if (spec.right != 0f) Geo.bodyToNe(0f, if (spec.right > 0f) sideM else -sideM, headingDeg)
    else Geo.bodyToNe(-sideM, 0f, headingDeg)
    return if (grid.query(from.north + pn, from.east + pe, from.down, nowMs) == CellState.FREE) 1f else 0f
}

/**
 * Smoothness: closeness of this spec to the last-chosen spec — HIGHER = smoother.
 * Identical specs (or no previous choice) score 1.0; distance is normalised per axis.
 */
fun smoothness(
    spec: PrimitiveSpec,
    last: PrimitiveSpec?,
    cfg: PlanConfig = PlanConfig(),
): Float {
    if (last == null) return 1f
    val d = kotlin.math.abs(spec.fwd - last.fwd) / max(cfg.speedCap, 1e-6f) +
        kotlin.math.abs(spec.right - last.right) / max(cfg.lateralCap, 1e-6f) +
        kotlin.math.abs(spec.down - last.down) / max(cfg.verticalCap, 1e-6f) +
        kotlin.math.abs(spec.yawRate - last.yawRate) / 30f
    return 1f / (1f + d)
}

/**
 * Exploration/information hook — WIRE-2 (frontier information gain) will fill this in.
 * Zero-weighted in PlanConfig until then; signature is real so wiring is a one-liner later.
 */
fun information(grid: GridView, from: RoutePoint, yawDeg: Float, goal: RoutePoint, nowMs: Long): Float {
    // TODO(W-2): information gain against the frontier set (grid + pose + goal), replace 0.0f
    return 0f
}

/**
 * Fold-7 visibility hook — FOL-1 (camera visibility of the goal/person) will fill this in.
 * Zero-weighted in PlanConfig until then; signature is real so wiring is a one-liner later.
 */
fun visibility(grid: GridView, from: RoutePoint, yawDeg: Float, goal: RoutePoint, nowMs: Long): Float {
    // TODO(FOL-1): goal-visibility / line-of-sight score (grid + pose + goal), replace 0.0f
    return 0f
}

/**
 * WEAVE-2R (DESIGN D-1, t_17c7e9ca): expected PARALLAX information gain of a lateral
 * primitive within its own stopping horizon — "zero when confident". PURE function,
 * soft additive term ONLY (the hard rules — collision gate, known-free first slice,
 * backup safety, crash envelope, blind-band veto — stay vetoes and live in PilotPlanner).
 *
 * Semantics (DESIGN D-1, verbatim contract):
 *  - Stopping horizon h = v*latencyS + v^2/(2*brakeAccel) + speedRuleMargin using the
 *    primitive's own horizontal speed; clamped to [1, horizonS*speedCap].
 *  - Candidate cells: UNKNOWN grid cells (the grid's 3-state query is the confidence
 *    signal; "seen-but-undecided" reads UNKNOWN too — declared simplification: depth-vs-
 *    parallax disagreement is not represented in the grid) sampled on a coarse lattice
 *    (stride = 2*cfg.cell) around every path point taken every 0.5 s: within h metres of
 *    the sample, within igSeenBandDeg of the primitive heading ("the view ahead"), and in
 *    the pose down-band (queried at from.down — the single pitch-0 camera layer inside
 *    BlindBandVeto.BAND_HALF_M of the pose altitude; declared: one layer, the others would
 *    only re-sample fog the pitch-0 camera provably cannot resolve).
 *  - Gain per unknown cell c per path sample i:
 *        min(1, perp_i(c) / (igBaselineFrac * dist_i(c)))
 *    where the baseline s_i is the primitive's LATERAL (body-right) displacement between
 *    now and sample i and perp_i(c) is its component perpendicular to the LOS bearing from
 *    sample i to c. Straight or pure-yaw primitives have s_i = 0 exactly -> IG = 0 exactly.
 *    Confident ahead (no UNKNOWN band cells) -> IG = 0 exactly (empty mean).
 *  - IG = mean over the UNKNOWN band cells of the max gain across samples, clamped [0, 1].
 *
 * Zero-weighted by default (PlanConfig.wWeaveIg = 0f): PilotPlanner does not even call this
 * when the weight is zero, so the frozen path is untouched.
 */
fun weaveInformation(
    spec: PrimitiveSpec,
    path: List<RoutePoint>,
    grid: GridView,
    from: RoutePoint,
    headingDeg: Float,
    nowMs: Long,
    cfg: PlanConfig,
): Float {
    // Zero lateral baseline: straight / pure-yaw primitives never earn IG (D-1, exact).
    if (spec.right == 0f || path.size < 2) return 0f
    if (cfg.igBaselineFrac <= 0f || cfg.igSeenBandDeg <= 0f) return 0f
    val v = hypot(spec.fwd.toDouble(), spec.right.toDouble()).toFloat()
    val h = (v * cfg.latencyS + v * v / (2f * cfg.brakeAccel) + cfg.speedRuleMargin)
        .coerceIn(1f, cfg.horizonS * cfg.speedCap)
    val (hN, hE) = Geo.bodyToNe(1f, 0f, headingDeg)          // primitive heading unit
    val (rN, rE) = Geo.bodyToNe(0f, 1f, headingDeg)          // body-right unit (baseline axis)
    val bandCos = cos(Math.toRadians(cfg.igSeenBandDeg.toDouble()).toFloat())
    val stride = 2f * cfg.cell                               // cost budget: lattice stride = 2*cell
    val sampleStride = max(1, (0.5f / cfg.dtS).toInt())      // cost budget: sample path every 0.5 s max
    val cell = cfg.cell
    // cell key -> best gain across samples (de-dupes cells seen from several samples).
    val best = HashMap<Long, Float>()
    var i = 0
    while (i < path.size) {
        val p = path[i]
        // lateral (body-right) displacement between now and this sample — the baseline
        val s = (p.north - from.north) * rN + (p.east - from.east) * rE
        if (s != 0f) {
            val absS = abs(s)
            var dn = -h
            while (dn <= h) {
                var de = -h
                while (de <= h) {
                    val dist = hypot(dn.toDouble(), de.toDouble()).toFloat()
                    // skip the degenerate near-sample point; cone filter keeps "ahead" only
                    if (dist >= 0.25f && (dn * hN + de * hE) >= bandCos * dist) {
                        val qn = p.north + dn
                        val qe = p.east + de
                        if (grid.query(qn, qe, from.down, nowMs) == CellState.UNKNOWN) {
                            val uN = dn / dist
                            val uE = de / dist
                            val rdotu = rN * uN + rE * uE
                            val perp = absS * sqrt(max(0f, 1f - rdotu * rdotu))
                            val gain = min(1f, perp / (cfg.igBaselineFrac * dist))
                            val ni = kotlin.math.floor(qn / cell).toLong()
                            val ej = kotlin.math.floor(qe / cell).toLong()
                            val key = (ni + 4096) * 100000L + (ej + 4096)
                            val prev = best[key]
                            if (prev == null || gain > prev) best[key] = gain
                        }
                    }
                    de += stride
                }
                dn += stride
            }
        }
        i += sampleStride
    }
    if (best.isEmpty()) return 0f
    var sum = 0f
    for (g in best.values) sum += g
    return (sum / best.size).coerceIn(0f, 1f)
}
