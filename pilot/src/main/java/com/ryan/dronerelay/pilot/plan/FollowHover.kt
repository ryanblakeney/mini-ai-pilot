package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.VelCmd
import kotlin.math.atan2

/**
 * FOL-1b (north-star rule 7): HOVER-AND-LOOK. When the follow planner cannot move (the carrot is
 * unreachable — stuck/LOOK veto forever) for longer than the runner's stall window, the runner
 * overrides the planner command with a POSITION HOLD that keeps yaw-steering the camera nose onto
 * the ground-truth target: fwd/right pinned to 0, the planner's OWN down-command passed through
 * (altitude control stays with the planner/floor), yaw proportional to the bearing error so the
 * target stays in the camera cone while the drone waits out the stall. Pure — pinned by
 * FollowHoverTest; the runner applies it only after (re-)anchoring on real motion commits.
 */

/** Stall duration (ms) since the last real motion commit (CRUISE/ARRIVE). Trivial helper. */
fun followStallMs(nowMs: Long, lastCommitMs: Long): Long = nowMs - lastCommitMs

/** Wrap a yaw error (deg) into (-180, 180] so the drone always turns the SHORT way. */
fun normYawErrDeg(errDeg: Float): Float {
    var e = (errDeg + 180f) % 360f
    if (e <= 0f) e += 360f
    return e - 180f
}

/**
 * Hover-and-look command: hold position (fwd=0, right=0), keep [plannerDown] (the planner's own
 * altitude command — this override never touches height), and yaw at kp * bearing-error (deg/s,
 * clamped to +/- maxYawDps) so the camera nose tracks the target. NED: bearing = atan2(dEast,
 * dNorth), clockwise from north, same convention as yawDeg everywhere. Facing the target (err ~ 0)
 * yields yawRate ~ 0 = a stable hover already pointed at the person — no oscillation by design.
 */
fun hoverLookCmd(
    droneN: Float,
    droneE: Float,
    droneYawDeg: Float,
    targetN: Float,
    targetE: Float,
    plannerDown: Float,
    kpDpsPerDeg: Float = 1.2f,
    maxYawDps: Float = 30f,
): VelCmd {
    val bearing = Math.toDegrees(atan2((targetE - droneE).toDouble(), (targetN - droneN).toDouble())).toFloat()
    val err = normYawErrDeg(bearing - droneYawDeg)
    val yawRate = (kpDpsPerDeg * err).coerceIn(-maxYawDps, maxYawDps)
    return VelCmd(0f, 0f, plannerDown, yawRate)
}
