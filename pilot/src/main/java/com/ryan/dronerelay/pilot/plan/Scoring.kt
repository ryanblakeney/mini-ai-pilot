package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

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
 * Camera parameters for the FOL-1 visibility cone (FOL1 design contract). The bridge rig ships
 * 448x252 depth at hfov 67 deg with a -15 deg gimbal; the camera sits camOffM AHEAD of the pose
 * origin (the SAME SIM-1 CAM_OFF_M calibration the MAP-1 rays use, Plan3dEval.kt).
 */
data class FollowCam(val hfovDeg: Float, val pitchDeg: Float, val camOffM: Float = 0.3f)

/**
 * FOL-1 (FOL1 design contract B): camera visibility of the goal — CONE * LOS, both pure.
 *
 * CONE: the camera is at `from + forward(yawDeg)*camOffM` (same offset convention as the depth
 * viewpoint); axes are yaw-then-pitch NED (pitch negative = down). The goal is in the cone iff
 * |atan2(right, forward)| <= hfov/2 AND the vertical angle fits the 16:9 vertical half-FOV
 * implied by hfov and the 252/448 aspect: vhalf = atan(tan(hfov/2) * 252/448). Outside -> 0f.
 *
 * LOS: march camera->goal in cell/2 steps; the first 0.6 m are SKIPPED (MAP-1 can never paint
 * its own near shadow, so free-space there is not evidence). score_los = FREE samples / total
 * samples in [0.6 m .. min(dist, losRangeM)]. UNKNOWN counts NOT free (locked rule "unknown is
 * not free") but the graded fraction keeps a gradient; an OCCUPIED sample beyond 0.6 m ends the
 * march immediately with score 0.
 */
fun visibility(
    grid: GridView,
    from: RoutePoint,
    yawDeg: Float,
    goal: RoutePoint,
    cam: FollowCam,
    losRangeM: Float,
    nowMs: Long,
): Float {
    val yaw = Math.toRadians(yawDeg.toDouble())
    val pitch = Math.toRadians(cam.pitchDeg.toDouble())
    val cy = cos(yaw).toFloat(); val sy = sin(yaw).toFloat()
    val cp = cos(pitch).toFloat(); val sp = sin(pitch).toFloat()
    // camera position and axes in NED (down POSITIVE): forward, right, down
    val camN = from.north + cam.camOffM * cy
    val camE = from.east + cam.camOffM * sy
    val camD = from.down
    val vn = goal.north - camN; val ve = goal.east - camE; val vd = goal.down - camD
    val fN = cp * cy; val fE = cp * sy; val fD = -sp          // pitch < 0 (down) -> fD > 0
    val rN = -sy;    val rE = cy                              // right = 90 deg clockwise (matches Geo.bodyToNe)
    val uN = sp * cy; val uE = sp * sy; val uD = cp           // camera DOWN axis (forward x right)
    val xF = vn * fN + ve * fE + vd * fD
    if (xF <= 0f) return 0f                                   // behind the camera plane
    val xR = vn * rN + ve * rE
    val xD = vn * uN + ve * uE + vd * uD
    val az = atan2(xR.toDouble(), xF.toDouble())
    val elev = atan2(-xD.toDouble(), hypot(xF.toDouble(), xR.toDouble()))
    val hHalf = Math.toRadians((cam.hfovDeg / 2f).toDouble())
    val vHalf = atan(tan(hHalf) * (252.0 / 448.0))            // 16:9 vertical half-FOV
    if (abs(az) > hHalf || abs(elev) > vHalf) return 0f       // cone fail -> 0
    // LOS march: cell/2 steps, first 0.6 m skipped, capped at losRangeM.
    val dist = sqrt(vn * vn + ve * ve + vd * vd).toDouble()
    val endM = min(dist, losRangeM.toDouble())
    if (endM <= 0.6) return 1f                                // nothing between cam and goal can occlude
    val step = grid.cfg.cell / 2f
    var freeN = 0; var totalN = 0
    var s = 0.6
    while (true) {
        val t = (s / dist).toFloat()
        val q = grid.query(camN + vn * t, camE + ve * t, camD + vd * t, nowMs)
        if (q == CellState.OCCUPIED) return 0f
        if (q == CellState.FREE) freeN++
        totalN++
        if (s >= endM - 1e-9) break
        val ns = s + step
        s = if (ns >= endM) endM else ns
    }
    if (totalN == 0) return 1f
    return freeN.toFloat() / totalN.toFloat()
}

/**
 * FOL-1b NOSE-CONE ALIGN: a smooth gradient version of the [visibility] CONE (no grid, no LOS
 * march) — 1f dead-on the goal down the camera optical axis, falling linearly to 0f at the cone
 * edge: max(0, 1 - max(|az|/hHalf, |elev|/vHalf)), same camera frame (pose + forward*camOffM,
 * yaw-then-pitch NED, pitch negative = down) and the same hfov/vhalf (16:9 from 448x252) as
 * [visibility]; 0f when the goal sits behind the camera plane. Where visibility() is a hard
 * in/out mask times an LOS fraction, this keeps a GRADIENT toward "nose on target" inside the
 * cone, so the planner prefers candidates that CENTRE the person, not merely include it. Pure —
 * pinned by ScoringNoseBiasTest; gated by PlanConfig.wNoseBias (default 0 = frozen wall intact).
 */
fun noseConeAlign(from: RoutePoint, yawDeg: Float, goal: RoutePoint, cam: FollowCam): Float {
    val yaw = Math.toRadians(yawDeg.toDouble())
    val pitch = Math.toRadians(cam.pitchDeg.toDouble())
    val cy = cos(yaw).toFloat(); val sy = sin(yaw).toFloat()
    val cp = cos(pitch).toFloat(); val sp = sin(pitch).toFloat()
    val camN = from.north + cam.camOffM * cy
    val camE = from.east + cam.camOffM * sy
    val camD = from.down
    val vn = goal.north - camN; val ve = goal.east - camE; val vd = goal.down - camD
    val fN = cp * cy; val fE = cp * sy; val fD = -sp          // pitch < 0 (down) -> fD > 0
    val rN = -sy;    val rE = cy
    val uN = sp * cy; val uE = sp * sy; val uD = cp
    val xF = vn * fN + ve * fE + vd * fD
    if (xF <= 0f) return 0f                                   // behind the camera plane
    val xR = vn * rN + ve * rE
    val xD = vn * uN + ve * uE + vd * uD
    val az = atan2(xR.toDouble(), xF.toDouble())
    val elev = atan2(-xD.toDouble(), hypot(xF.toDouble(), xR.toDouble()))
    val hHalf = Math.toRadians((cam.hfovDeg / 2f).toDouble())
    val vHalf = atan(tan(hHalf) * (252.0 / 448.0))            // 16:9 vertical half-FOV
    val off = max(abs(az) / hHalf, abs(elev) / vHalf)
    return max(0f, (1f - off).toFloat())
}

/**
 * LEGACY PLAN-3Da stub signature (FROZEN wall: ScoringTest.kt stays byte-identical and still
 * asserts 0f here — its off-cone 45 deg goal falls out of the default cone). Delegates to the
 * FOL-1 cone/LOS function with the locked default camera; PilotPlanner calls the full overload.
 */
fun visibility(grid: GridView, from: RoutePoint, yawDeg: Float, goal: RoutePoint, nowMs: Long): Float =
    visibility(grid, from, yawDeg, goal, FollowCam(67f, -15f), 6.5f, nowMs)
