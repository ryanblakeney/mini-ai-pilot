package com.ryan.dronerelay.pilot.plan

import kotlin.math.sqrt

/**
 * PLAN-3Db step 4 (t_2875e54f): the sensing-range speed cap.
 *
 * A 5 cm-wide pole stops being detectable when it subtends fewer than 3 px: at horizontal focal
 * length fx (pixels) the farthest distance at which it is still >= 3 px wide is
 * d_see = fx * poleWidthM / minPx (the pixel width of a w-metre object at range d is
 * w * fx / d). A speed is only honest if the drone can stop INSIDE that visible range, so the
 * cap is the inverse of the SAME forward braking model RyanSafeCheck certifies with
 * (RyanSafeCheck.backupSafe: d = v·latencyS + v²/(2·brakeAccel)), applied to the sense headroom
 * d_see − bufM.
 *
 * NOTE on the inverse: [brakingSpeedForDistance] is the EXACT analytic inverse of that forward
 * model. RyanSafeCheck.maxSafeSpeed keeps its FROZEN SAFE_GUIDE-step-3 constant form
 * (−1.6 + √(2.56 + 16·headroom))/4 (pinned by the RyanSafeStep wall and PlanTestSupport.vRule);
 * this helper is used for the sense cap, whose agreed target numbers (d_see 5.64 m, v_sense
 * ≈ 3.0 m/s at fx 338.43 px, buf 1.0 m, latency 0.8 s, a 2.0 m/s²) are exactly the exact-inverse
 * values AND satisfy the forward-model round trip v·L + v²/(2a) ≤ d_see − buf by equality.
 */

/**
 * Exact inverse of the RyanSafeCheck forward braking model: the largest v >= 0 with
 * v·latencyS + v²/(2·brakeAccel) <= dM. Solving v² + 2aL·v − 2a·d = 0 for the positive root:
 * v = −a·L + √((a·L)² + 2·a·d). 0 when there is no stopping room.
 */
fun brakingSpeedForDistance(dM: Float, latencyS: Float, brakeAccel: Float): Float {
    if (dM <= 0f || brakeAccel <= 0f) return 0f
    val a = brakeAccel.toDouble()
    val l = latencyS.toDouble()
    val v = -a * l + sqrt(a * l * a * l + 2.0 * a * dM.toDouble())
    return if (v < 0.0) 0f else v.toFloat()
}

/**
 * The sense cap (m/s): max speed that stops inside the range at which a [poleWidthM]-metre pole
 * is still at least [minPx] px wide on a camera with horizontal focal length [fxPx], minus a
 * [bufM] sense buffer. At the step-1 eval camera (HFOV 67 deg at width 448 px ->
 * fx = 224/tan(33.5°) ≈ 338.43) with the design defaults this is d_see ≈ 5.64 m, and with
 * latency 0.8 s / brake 2.0 m/s² the cap is v_sense ≈ 3.0 m/s.
 */
fun senseSpeedCapMps(
    fxPx: Float,
    poleWidthM: Float = 0.05f,
    minPx: Float = 3f,
    bufM: Float = 1f,
    latencyS: Float,
    brakeAccel: Float,
): Float {
    val dSee = fxPx * poleWidthM / minPx
    val headroom = if (dSee - bufM > 0f) dSee - bufM else 0f
    return brakingSpeedForDistance(headroom, latencyS, brakeAccel)
}
