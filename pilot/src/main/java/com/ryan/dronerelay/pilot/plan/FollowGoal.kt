package com.ryan.dronerelay.pilot.plan

import kotlin.math.hypot

/**
 * FOL-1 (design contract D): the follow-carrot — a PURE goal generator for follow-with-avoidance.
 * The planner is never told "the person"; it is handed a RoutePoint carrot exactly like a route
 * carrot, so avoidance, envelopes and the frozen scoring are untouched.
 *
 * World frame is the usual NED (down POSITIVE): a person standing on the ground with centre 0.875 m
 * above the floor has d = -0.875.
 */
data class FollowTarget(
    val north: Float,
    val east: Float,
    val down: Float,
    val velN: Float,
    val velE: Float,
) {
    /** Ground-plane speed of the target (m/s) — the vertical component is not followed. */
    val speed: Float get() = hypot(velN, velE)
}

/** Standoff clamp: the carrot never sits closer than 4 m nor farther than 6 m behind the target. */
fun standoffBand(standoffM: Float): Float = standoffM.coerceIn(4f, 6f)

/**
 * The follow carrot for one plan tick.
 *
 * - Moving target (speed >= [stallSpeedMps]): lead the target along its OWN velocity by
 *   `leadS * speedScale` (the runner wires speedScale = cfg.followSpeedScale, leadS = --target-lead),
 *   then pull the carrot BACK along the velocity direction by the banded standoff: the drone holds
 *   the standoff point BEHIND the moving person, never on top of it. carrot.down = cruiseDown.
 * - Stationary target: carrot = target minus standoff along the drone->target direction (hover
 *   standoff on the near side of the person; caller-provided standoff, banded).
 * - Degenerate (target at/behind the drone, dh < 1 mm): carrot = target (planner ARRIVE gate takes
 *   over; no division by zero).
 *
 * Pure — pinned by FollowGoalTest.
 */
fun followCarrot(
    target: FollowTarget,
    drone: RoutePoint,
    standoffM: Float,
    cruiseDown: Float,
    leadS: Float = 1.0f,
    speedScale: Float = 1f,
    stallSpeedMps: Float = 0.05f,
): RoutePoint {
    val s = standoffBand(standoffM)
    val sp = target.speed
    if (sp < stallSpeedMps) {
        val dn = target.north - drone.north
        val de = target.east - drone.east
        val dh = hypot(dn.toDouble(), de.toDouble()).toFloat()
        if (dh < 1e-3f) return RoutePoint(target.north, target.east, cruiseDown)
        return RoutePoint(target.north - dn / dh * s, target.east - de / dh * s, cruiseDown)
    }
    val lead = leadS * speedScale
    val pn = target.north + target.velN * lead
    val pe = target.east + target.velE * lead
    val dirN = target.velN / sp
    val dirE = target.velE / sp
    return RoutePoint(pn - dirN * s, pe - dirE * s, cruiseDown)
}

/**
 * FOL-1b CARROT HYSTERESIS (seed-5014 class): a target slowing near the drone makes the raw
 * [followCarrot] side/direction flip between plan ticks (moving branch leads along velocity,
 * stationary branch anchors on the drone->target line), and the flapping goal feeds the stuck
 * veto. This filter re-anchors the issued carrot ONLY when the target is genuinely moving fast
 * (targetSpeedMps >= [stallSpeedMps]) AND the raw carrot has drifted >= [releaseM] from the last
 * frozen anchor; otherwise the frozen anchor is held (a moving carrot legitimately shifts <1.5 m
 * per 150 ms tick — holding it is the point). Returns (issued, newFrozen); frozen == null on the
 * first tick anchors immediately. Pure — pinned by FollowCarrotHysteresisTest.
 */
fun followCarrotHysteresis(
    frozen: RoutePoint?,
    carrot: RoutePoint,
    targetSpeedMps: Float,
    releaseM: Float = 1.5f,
    stallSpeedMps: Float = 0.15f,
): Pair<RoutePoint, RoutePoint> {
    if (frozen == null) return Pair(carrot, carrot)
    if (targetSpeedMps >= stallSpeedMps && horizDist(frozen, carrot) >= releaseM) return Pair(carrot, carrot)
    return Pair(frozen, frozen)
}
