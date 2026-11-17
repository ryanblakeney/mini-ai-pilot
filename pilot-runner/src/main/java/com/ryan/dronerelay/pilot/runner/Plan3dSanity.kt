package com.ryan.dronerelay.pilot.runner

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
 * (a) the settled pose is inside the crash envelope ([marginClearanceM] = the signed
 * minBoxClearance WITH the CRASH_MARGIN_M 0.65 applied — <= 0 means the spawn cell is a
 * blocked cell), OR (b) the settled pose is farther than [maxSpawnDistM] in 3-D from the
 * scene start the bridge just reported ([startNED] = scene_load S reply [n, e, alt AGL];
 * 3-D covers wrong-ALTITUDE spawns like the observed 7.6 m landing of a 4.7 m scene).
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
