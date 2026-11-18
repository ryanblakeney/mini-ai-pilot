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
 * Signed distance from point (n,e,d) to the SURFACE of [box], inflated by [margin] on every face.
 * Outside: Euclidean distance to the nearest surface point (> 0). Inside the expanded box:
 * the penetration depth (negative). Exactly on the surface: 0.
 *
 * FIX 7a (t_bd5a3add, smoke21 seed5000): this is NOT the twin's contact test. Per-face inflation
 * counts a point diagonally past a corner as contact whenever it is within [margin] of EVERY face
 * plane — strictly stricter than the twin's physical DRONE_CONTACT_M sphere (smoke21: a point
 * 0.81 m Euclidean off the true pole was "inside" the 0.65-inflated AABB and produced a false
 * crash while the GT monitor's Euclidean margin-0 distance said clean). The verdict and the GT
 * monitor must both measure with margin 0 through [twinContactDistanceM] / [minBoxClearance].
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

/**
 * FIX 7a (t_bd5a3add, smoke21 seed 5000): the ONE twin-contact clearance function shared by the
 * eval's crash verdict AND its GT monitor, so they cannot diverge again. The twin's DRONE_CONTACT_M
 * rule is a physical sphere: contact <=> the EUCLIDEAN point->true-AABB-surface distance is
 * <= [contactM]. This function returns (that Euclidean surface distance) - contactM, i.e.
 * <= 0 <=> inside the contact sphere (0 => penetration counts).
 *
 * The per-face inflated variant pointBoxDistance(..., margin = contactM) is STRICTER at corners
 * and edges (a point within contactM of BOTH face planes diagonally past a corner reads as
 * "inside the inflated box" there even when the Euclidean surface distance is larger — smoke21:
 * 0.60/0.55 off the two faces of a 12 cm pole => inflated-inside but surface distance 0.81 m,
 * a false crash while the Euclidean GT monitor said clean). Verdict code MUST use this function,
 * never the inflated variant. The GT monitor measures margin-0 [minBoxClearance] and flags
 * violations at <= contactM — arithmetically the same predicate through the same function.
 */
fun twinContactDistanceM(n: Float, e: Float, d: Float, boxes: List<Box>, contactM: Float): Float =
    minBoxClearance(n, e, d, boxes, 0f) - contactM

/** Horizontal (north/east) distance — reached_err / fence measure. */
fun horizDist(n1: Float, e1: Float, n2: Float, e2: Float): Float = hypot((n2 - n1).toDouble(), (e2 - e1).toDouble()).toFloat()
