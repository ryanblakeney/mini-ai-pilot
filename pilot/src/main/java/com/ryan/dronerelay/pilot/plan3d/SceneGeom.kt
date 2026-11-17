package com.ryan.dronerelay.pilot.plan3d

import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** An axis-aligned spawned obstacle box in the NED world frame (centre + FULL size, metres). */
data class Box(val north: Float, val east: Float, val down: Float, val sx: Float, val sy: Float, val sz: Float) {
    val nMin: Float get() = north - sx / 2f
    val nMax: Float get() = north + sx / 2f
    val eMin: Float get() = east - sy / 2f
    val eMax: Float get() = east + sy / 2f
    val dMin: Float get() = down - sz / 2f
    val dMax: Float get() = down + sz / 2f
}

/**
 * Signed distance from point (n,e,d) to the SURFACE of [box], inflated by [margin] on every face
 * (the twin's DRONE_CONTACT_M usage in the PLAN-3D eval: crash <=> distance with margin 0.65 <= 0).
 * Outside: Euclidean distance to the nearest surface point (> 0). Inside the expanded box:
 * the penetration depth (negative). Exactly on the surface: 0.
 */
fun pointBoxDistance(n: Float, e: Float, d: Float, box: Box, margin: Float = 0f): Float {
    val nMin = box.nMin - margin; val nMax = box.nMax + margin
    val eMin = box.eMin - margin; val eMax = box.eMax + margin
    val dMin = box.dMin - margin; val dMax = box.dMax + margin
    val gN = max(max(nMin - n, n - nMax), 0f)
    val gE = max(max(eMin - e, e - eMax), 0f)
    val gD = max(max(dMin - d, d - dMax), 0f)
    if (gN > 0f || gE > 0f || gD > 0f) return sqrt(gN * gN + gE * gE + gD * gD)
    // inside (or on the boundary): negative penetration depth = smallest distance to any face
    val pen = min(min(n - nMin, nMax - n), min(min(e - eMin, eMax - e), min(d - dMin, dMax - d)))
    return -pen
}

/** Smallest signed point->box-surface distance over [boxes] (infinite when empty). */
fun minBoxClearance(n: Float, e: Float, d: Float, boxes: List<Box>, margin: Float = 0f): Float {
    var best = Float.POSITIVE_INFINITY
    for (b in boxes) {
        val s = pointBoxDistance(n, e, d, b, margin)
        if (s < best) best = s
    }
    return best
}

/** Horizontal (north/east) distance — reached_err / fence measure. */
fun horizDist(n1: Float, e1: Float, n2: Float, e2: Float): Float = hypot((n2 - n1).toDouble(), (e2 - e1).toDouble()).toFloat()
