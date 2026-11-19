package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.PlanConfig
import com.ryan.dronerelay.pilot.plan.SmearRamp
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import kotlin.math.sqrt

/**
 * PLAN-3D rig-sanity gates (t_bd5a3add, smoke 2026-11-17). Two rig failures masqueraded as
 * policy verdicts: (1) every seed after the first started where the previous seed DIED
 * (bridge scene_load never moved the drone) and "crashed" at t=20.1 s — 1 s of flight plus
 * the 20 s land-wait; (2) a 212 s Unity freeze froze the pose clock and seeds burned their
 * full 60 s climb budgets. These helpers are pure and socket-free so they are unit-testable.
 */

/**
 * spawn_invalid tripwire: after the pre-flight settle, the spawn is invalid when EITHER
 * (a) the settled pose is inside the crash envelope ([marginClearanceM] = the FIX 7a twin-sphere
 * clearance twinContactDistanceM — the Euclidean point->true-surface distance MINUS the contact
 * margin 0.65; <= 0 means the spawn sits inside the twin's physical contact sphere), OR
 * (b) the settled pose is farther than [maxSpawnDistM] in 3-D from the scene start the bridge
 * just reported ([startNED] = scene_load S reply [n, e, alt AGL]; 3-D covers wrong-ALTITUDE
 * spawns like the observed 7.6 m landing of a 4.7 m scene).
 * [startNED] null (scene without start_ned / older bridge) judges on (a) only.
 * Returns a human-readable defect detail, or null when the spawn is sane.
 */
fun spawnInvalidReason(
    settledN: Float, settledE: Float, settledAlt: Float,
    startNED: DoubleArray?, marginClearanceM: Float,
    maxSpawnDistM: Float = 1.0f,
): String? {
    if (marginClearanceM.isFinite() && marginClearanceM <= 0f)
        return "settled inside crash envelope (clr=$marginClearanceM)"
    if (startNED != null && startNED.size == 3) {
        val dn = (settledN - startNED[0].toFloat()).toDouble()
        val de = (settledE - startNED[1].toFloat()).toDouble()
        val da = (settledAlt - startNED[2].toFloat()).toDouble()
        val d3 = sqrt(dn * dn + de * de + da * da).toFloat()
        if (d3 > maxSpawnDistM)
            return "settled %.2fm from scene start (start=[%s], pose=(%.2f,%.2f,%.2f))"
                .format(d3, startNED.joinToString(), settledN, settledE, settledAlt)
    }
    return null
}

/**
 * FIX H self-contact probe (t_bd5a3add smoke8, 2026-11-17): the grid-in-hand extension of
 * [spawnInvalidReason]. The TRUE-box check above cannot see what the PLANNER will trip on:
 * smoke8's true 192x108 grid legitimately held ground-return OCCUPIED cells whose centres sat
 * inside the drone's own z-band at hover, so every envelope-checked primitive self-collided at
 * worldPoints[0] and the planner never got a fair field. The probe walks increasing radii
 * (default 0.3/0.5/0.7/0.9 m — the ladder that spans the 0.35 plan envelope up through the
 * failed 0.95 experiment) around the spawn pose and returns the FIRST radius whose ball
 * contains an OCCUPIED cell CENTRE (Euclidean 3-D, centre-to-pose; UNKNOWN never counts — a
 * cold/unknown spawn is not a rig fault). [occCenters] = centres of the cells the grid marks
 * OCCUPIED right now (RollingGrid.occupancySnapshot -> VoxelKeys.centerOf). null = clear at
 * every radius: the planner gets a fair field.
 */
fun selfContactRadiusM(
    poseN: Float, poseE: Float, poseD: Float,
    occCenters: List<DoubleArray>,
    radiiM: FloatArray = floatArrayOf(0.3f, 0.5f, 0.7f, 0.9f),
): Float? {
    var nearest = Double.POSITIVE_INFINITY
    for (c in occCenters) {
        val d = dist3(poseN, poseE, poseD, c)
        if (d < nearest) nearest = d
    }
    for (m in radiiM) if (nearest <= m) return m
    return null
}

/** OCCUPIED centres within [radiusM] of the pose, nearest-first — the selfcontact print payload. */
fun occupiedCentersWithin(
    poseN: Float, poseE: Float, poseD: Float,
    occCenters: List<DoubleArray>, radiusM: Float,
): List<DoubleArray> =
    occCenters.filter { dist3(poseN, poseE, poseD, it) <= radiusM }
        .sortedBy { dist3(poseN, poseE, poseD, it) }

private fun dist3(poseN: Float, poseE: Float, poseD: Float, c: DoubleArray): Double {
    val dn = c[0] - poseN; val de = c[1] - poseE; val dd = c[2] - poseD
    return sqrt(dn * dn + de * de + dd * dd)
}

/**
 * sim_stall watchdog gate: TRUE once more than [stallMs] has passed without ANY new pose
 * while the seed is airborne. The runner tracks the newest pose by object identity
 * (P frames are parsed into fresh PoseTrue instances), so a frozen sim or a silent bridge
 * shows up as "pose clock not advancing" and ends the seed in 10 s instead of pretending
 * to fly for 60 s (climb) / 180 s (loop) while the land-wait made every failure look
 * like t=20.1 s.
 */
fun simStall(nowMs: Long, lastPoseChangeMs: Long, stallMs: Long = 10_000L): Boolean =
    nowMs - lastPoseChangeMs > stallMs

// ============================ FIX I (t_bd5a3add): gate wiring + ground plane ============================

/**
 * p3dc (PLAN-3Db finding 3 + FOL-1 attribution 2-3, t_c7b5891c): the EVAL's smear-ramp constants,
 * documented choice (PlanConfig.smearRamp):
 *  - at d <= 1.5 m the requirement drops 1.10 -> 0.65 + 0.15 = 0.80, so a midline point of a 1.6 m
 *    corridor 0.8 m off each smeared thin blob becomes legal (required(0.8) = 0.80, the ramp's
 *    EPS convention passes the fixed point — see ThinBlobClearance.pointClear);
 *  - the FULL 1.10 m budget is restored from d = 5.0 m (the fine grid's near range ends at ~6 m, so
 *    the entire far-field coarse smear class keeps the complete 0.45 budget byte-identically);
 *  - slope = (0.45-0.15)/(5.0-1.5) = 0.086 << 1 keeps g(d) = d - smear(d) strictly increasing, so
 *    the min-distance probe predicate stays EXACT (SmearRamp invariant).
 * Overridable per-run via the --smear-near-d / --smear-full-d / --smear-near-m / --smear-full-m
 * Plan3dEval flags (absent = these constants).
 */
const val SMEAR_RAMP_NEAR_D_M = 1.5f
const val SMEAR_RAMP_FULL_D_M = 5.0f
const val SMEAR_RAMP_NEAR_M = 0.15f
const val SMEAR_RAMP_FULL_M = 0.45f

/**
 * FIX I BUG 1: the SINGLE source of truth for the eval planner config. The gate semantics in
 * PilotPlanner (frozen, read-only) are exactly: `if (cfg.crashContactM > 0f)` (PilotPlanner.kt
 * line 184) enables BOTH the crash-contact envelope on the committed primitive polyline and the
 * same-envelope check on its backup braking line; crashContactM <= 0 skips both (the frozen
 * default 0f means "gate OFF"). There is NO separate `clearanceMargin`/`groundElevationM` field
 * in PlanConfig — PlanConfig.crashContactM > 0 IS the gate switch and the (non-zero) clearance
 * margin at once; every other margin (pathMargin 0.5, brakingCheckRadius 0.3, speedRuleMargin
 * 0.5) already ships non-zero in the frozen defaults. Constructing the config HERE (one call
 * site, unit-tested) is what makes a later silent override to 0f impossible: the runner asserts
 * at startup that the value it hands PilotPlanner is the value it asked for.
 */
fun plan3dPlanConfig(
    planContactM: Float = 0.35f,
    smearNearD: Float = SMEAR_RAMP_NEAR_D_M,
    smearFullD: Float = SMEAR_RAMP_FULL_D_M,
    smearNearM: Float = SMEAR_RAMP_NEAR_M,
    smearFullM: Float = SMEAR_RAMP_FULL_M,
): PlanConfig = PlanConfig(
    lookTimeoutS = 4.0f, stuckTimeoutS = 16.0f, lookYawRateDps = 25.0f,
    crashContactM = planContactM,
    // FIX 11b (t_bd5a3add smoke23 D1): twin-actuation floor — Blocks deadzones sub-0.35 m/s
    // commands and the v=0.4 primitive ramp commits ~0.33 m/s, so every twin/eval/replay path
    // must floor committed motion to 0.4 m/s (see PlanConfig.commitSpeedFloorMps).
    commitSpeedFloorMps = 0.4f,
    // FIX 15 (t_bd5a3add class B1): per-sample backup grace — the live smoke27/seed5022
    // mid-route mixed-paint-edge starvation happens under THIS eval config; the frozen pilot
    // wall pins the plain PlanConfig() semantics (see PlanConfig.backupPerSampleGrace), so the
    // arm is opted in HERE rather than by default.
    backupPerSampleGrace = true,
    // p3dc (same opt-in pattern as backupPerSampleGrace above): range-dependent thin-blob smear
    // ramp. The frozen wall pins the flat rule via default-null PlanConfig() everywhere; the
    // PLAN-3Db 18-stuck livelock class (flat 1.10 m thin envelope vs mapped thin OCC at 1.13-3.66 m
    // with true clearance >= 1.1 m) happens under THIS eval config, so the ramp is opted in HERE
    // (see PlanConfig.smearRamp + SMEAR_RAMP_* constants above for the evidence + constants).
    smearRamp = SmearRamp(nearD = smearNearD, fullD = smearFullD, nearM = smearNearM, fullM = smearFullM),
)

/**
 * FIX 13 (t_bd5a3add smoke25 seed5001): the SINGLE pilot-planner wiring factory — the one
 * construction site that pins route-planner and commit gate to the SAME PlanConfig.
 *
 * THE BUG (spawn-paralysis root cause, proven offline on the smoke25_s5001 replay): the runner
 * built `RyanAstar()` with the DEFAULT PlanConfig (crashContactM = 0) while PilotPlanner certified
 * commits with planCfg.crashContactM = 0.65 + BlobEnvelope + the FIX 7b thin-blob 1.10 m smear
 * clearance. FIX 1's routeMargin = max(pathMargin, crashContactM) and FIX 7b's thin inflation
 * are read from the A*'s OWN cfg — with the default they degenerated to 0.5 m centre-based
 * inflation with NO thin ring, so A* happily threaded coarse cells measured 0.64 m (centre) /
 * 0.50 m (cell VOLUME) from a mapped thin pole and 0.73 m from thin blobs (frozen-smoke evidence:
 * every emitted first-leg waypoint sat inside the lane the gate vetoes). FIX 7b's own doc names
 * this pathology — "the search must never thread lanes the commit gate will forever veto (the
 * smoke19/21 crawl-paralysis class)" — the shared thin rule existed on both sides but was never
 * CONNECTED at the call site: routes threaded, every forward primitive the gate ever accepted
 * was rejected (live: contact column ~42/tick, offline subtypes: forward survivors die CRASH at
 * the route corridor cells), only lateral micro-crawls committed, net 0.77 m in 70 s, STUCK.
 *
 * The fix is the wiring: RyanAstar MUST receive the plan config it is committed to satisfy.
 * Route inflation then matches (actually slightly exceeds, cell/2 pad) the gate radius, A* bends
 * around the smear shadow, and the same offline replay commits along the route to net_north
 * 5.48 m (goal_d 8.07 -> 3.68). :pilot code is UNTOUCHED (gate battery hot path unchanged;
 * plan_ms impact limited to A*: margin 0.5 -> 0.65 centre queries + the memoized thin ring).
 */
fun plan3dPilotPlanner(grid: GridView, cfg: PlanConfig, clock: () -> Long): PilotPlanner =
    PilotPlanner(grid, cfg, RyanAstar(cfg), RyanSafeCheck(), clock)

/**
 * FIX I BUG 2: ground-plane veto removal, runner-only (no :pilot edit). Depth returns from the
 * ground legitimately map OCCUPIED cells; when a ground cell lands in the drone's OWN column /
 * z-band (smoke8/9: cell centre ~0.06 m from the hover pose) the crash envelope vetoes EVERY
 * primitive at worldPoints[0] — no finite margin survives, all-reject forever. PilotConfig has
 * no groundElevation field, so the runner encodes the scene's ground plane itself: every
 * OCCUPIED cell whose CENTRE lies within one cell of [groundElevationDownM] (the surface band —
 * the surface row, one row above, one row below in the down-positive NED frame) is pushed to
 * FREE through the public store API (updateCell with a delta saturating the clamp at lMin,
 * which stateOf() reads as FREE) — the ground provably is not free-flight obstacle space and the
 * planner must not treat mapped ground returns as in-flight obstacles. Cells deeper than the
 * band stay OCCUPIED (solid earth), so descent primitives remain honestly blocked a cell below
 * the surface. Non-finite [groundElevationDownM] disables the clear (returns 0).
 * Returns the number of cells cleared.
 */
fun clearGroundPlane(grid: RollingGrid, groundElevationDownM: Float, nowMs: Long): Int {
    if (!groundElevationDownM.isFinite()) return 0
    val c = grid.cfg.cell
    val lo = groundElevationDownM - c
    val hi = groundElevationDownM + c
    // any delta <= lMin - lMax guarantees (base + delta) clamps to lMin for every stored base,
    // and |lMin| > decayCutoff with lMin <= freeAt -> stateOf = FREE (never UNKNOWN, so the
    // known-FREE commit/backup gates see the band as honestly clear).
    val eraseDelta = grid.cfg.lMin - grid.cfg.lMax
    var cleared = 0
    for ((key, _) in grid.occupancySnapshot(nowMs)) {
        val cd = VoxelKeys.centerOf(grid.cfg, key)[2]
        if (cd >= lo && cd <= hi) {
            grid.updateCell(key, eraseDelta, nowMs)
            cleared++
        }
    }
    return cleared
}
