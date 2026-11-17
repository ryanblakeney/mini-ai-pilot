package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.hypot
import kotlin.math.max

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
