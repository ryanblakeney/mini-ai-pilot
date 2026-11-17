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
 * sim_stall watchdog gate: TRUE once more than [stallMs] has passed without ANY new pose
 * while the seed is airborne. The runner tracks the newest pose by object identity
 * (P frames are parsed into fresh PoseTrue instances), so a frozen sim or a silent bridge
 * shows up as "pose clock not advancing" and ends the seed in 10 s instead of pretending
 * to fly for 60 s (climb) / 180 s (loop) while the land-wait made every failure look
 * like t=20.1 s.
 */
fun simStall(nowMs: Long, lastPoseChangeMs: Long, stallMs: Long = 10_000L): Boolean =
    nowMs - lastPoseChangeMs > stallMs
