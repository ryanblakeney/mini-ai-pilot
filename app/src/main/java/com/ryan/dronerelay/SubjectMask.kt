package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.tan

/**
 * The tracker's live estimate of the FOLLOWED SUBJECT, as maintained by [FollowV2Behavior] (the same
 * estimate that feeds the x93 policy obs: dims 24 bearing err, 25 range, 27 tss). NOT ground truth.
 *
 * @param bearingRad person bearing RELATIVE TO THE NOSE, wrapped (== obs dim 24, FollowV2Behavior bErr)
 * @param rangeM   drone->person range in metres (== obs dim 25 raw range)
 * @param tssSec   time since the tracker last saw the person (== obs dim 27 raw tss)
 */
data class SubjectEst(val bearingRad: Double, val rangeM: Double, val tssSec: Double)

/**
 * ENV-2-R2 SUBJECT-BOX DEPTH MASK — pure port of the proven python `mask_subject` spec (ENV-2 sim:
 * shield active 90.3% -> 44.4% of moving ticks). ROOT CAUSE it kills: the walked subject's own depth
 * returns enter [OccMap] as confirmed points; the depth model's scale drift pulls them ~1 m toward the
 * drone; with a 30 s TTL the stale hits form a GHOST TRAIL exactly in the StopShield's forward
 * ray_clear beam, pinning stop_v to ~0 (freeze). Dropping the tracked subject's own pixels from the
 * metric depth BEFORE backprojection removes the trail at the source; the depth window below means a
 * real obstacle in front of / behind the subject still survives.
 *
 * Geometry (VERBATIM from the deployed spec, metres + pixels at the grid's own resolution):
 *  - box columns: tracker-estimate bearing +- [HALF_M] metres at the estimate range (u0 = cx + fx*tan(b),
 *    half-width du = fx*half/range px),
 *  - box rows: the projected feet..head extent at the ACTUAL gimbal pitch: pixel v for a world height y
 *    is cy + fx*tan(pitch - atan2(y - zAgl, range)) evaluated at y = H_LO_M (-0.2) and H_HI_M (+2.1)
 *    (i.e. a ground-anchored person column from -0.2 m to +2.1 m above the ground plane under the drone,
 *    expressed relative to the drone height z_agl == altM), clamped to the image,
 *  - depth window: only pixels with  0.6r - 0.3 < d < 1.4r + 0.5  (r = estimate range) are zeroed, so
 *    pixels far outside the estimated subject shell (e.g. a very near surface or the far cap) survive.
 *    NOTE (pinned by SubjectMaskWindowTest): at r=8 the floor is 4.5 m, so a real obstacle 1.5 m IN
 *    FRONT of the subject (6.5 m) is inside the window and IS masked — documented spec behaviour, the
 *    shield fails safe (extra stop room), the ghost trail is the failure this trades against.
 *  - no-ops: range < [R_MIN_M] (0.8 m); estimate outside the view cone
 *    |b| > HFOV/2 + atan2(half, r); camera constants identical to [DepthCloudMath.backproject]
 *    (fx = w/2/tan(HFOV/2), square pixels, centre principal point, app HFOV 72 deg — the app pinhole,
 *    deliberately NOT the python crop's 67.1).
 *
 * Zeroed pixels are skipped by backprojection: [DepthCloudMath.backproject] requires
 * d.isFinite() && d >= nearM (0.3 m), and 0 < 0.3 — VERIFIED at DepthCloudMath.kt L58.
 *
 * Call-site gating lives in [DepthCloudMapper] (fresh-estimate tss <= [MAX_TSS_SEC] s, Pilot's
 * subjectMaskEnabled flag, range validity), matching the sim call site: mask applied ONLY when a fresh
 * tracker estimate exists, no-op otherwise.
 */
object SubjectMask {
    const val HALF_M = 0.8            // spec default half-width
    const val H_LO_M = -0.2           // metres (person column bottom, just below the ground plane)
    const val H_HI_M = 2.1            // metres (person column top, head clearance)
    const val R_MIN_M = 0.8           // rw < 0.8 m: no-op (subject under the camera)
    const val MAX_TSS_SEC = 0.5       // freshness gate (sim call-site spec)
    const val HFOV_DEG = 72.0         // the app camera constant, same as DepthCloudMath.backproject default

    /**
     * Zero the tracked subject's pixels IN PLACE in [zd] (metric metres, row-major w x h, AFTER
     * DepthCloudMath.remapMetric, BEFORE backproject). Returns the number of pixels actually zeroed
     * (0 for every no-op path).
     */
    fun apply(
        zd: FloatArray, w: Int, h: Int,
        yawRad: Double, pitchDeg: Double, zAgl: Double,
        est: SubjectEst,
        half: Double = HALF_M, hLo: Double = H_LO_M, hHi: Double = H_HI_M,
    ): Int {
        if (!est.rangeM.isFinite() || est.rangeM < R_MIN_M) return 0
        // ex/ey = world offset to the estimate (python: est - pos). SubjectEst carries them directly:
        // rw = the estimate range, b = wrap(bearingRad) (bearing RELATIVE TO HEADING), so
        // ex = rw*cos(yaw+b), ey = rw*sin(yaw+b) — only rw and b enter the math below.
        val rw = est.rangeM
        val fx = w / 2.0 / tan(Math.toRadians(HFOV_DEG) / 2.0)
        val cx = w / 2.0; val cy = h / 2.0
        val b = OccMap.wrap(est.bearingRad)
        if (abs(b) > Math.toRadians(HFOV_DEG) / 2.0 + atan2(half, rw)) return 0   // outside the view cone
        val u0 = cx + fx * tan(b)
        val du = fx * half / rw                                 // half-width in px at range rw
        val th = Math.toRadians(pitchDeg)                       // actual gimbal pitch, nose-down negative
        // feet..head rows at the ACTUAL gimbal pitch, EXACTLY the spec: v = cy + fx*tan(th - atan2(y - z_agl, rw))
        // evaluated at y = hLo, hHi — a ground-anchored person column (h_lo below the ground line under the
        // drone, h_hi head clearance), converted to drone-relative elevation by the z_agl subtraction.
        val vFeet = cy + fx * tan(th - atan2(hLo - zAgl, rw))
        val vHead = cy + fx * tan(th - atan2(hHi - zAgl, rw))
        val uLo = kotlin.math.floor(u0 - du).toInt().coerceAtLeast(0)
        val uHi = kotlin.math.ceil(u0 + du).toInt().coerceAtMost(w - 1)
        val vLo = minOf(vFeet, vHead).toInt().coerceAtLeast(0)      // toInt truncates toward zero: >=0 floors
        val vHi = kotlin.math.ceil(maxOf(vFeet, vHead)).toInt().coerceAtMost(h - 1)
        if (uHi < uLo || vHi < vLo) return 0
        val dLo = 0.6 * rw - 0.3
        val dHi = 1.4 * rw + 0.5
        var masked = 0
        var v = vLo
        while (v <= vHi) {
            val row = v * w
            var u = uLo
            while (u <= uHi) {
                val d = zd[row + u]
                if (d > dLo && d < dHi) { zd[row + u] = 0f; masked++ }
                u++
            }
            v++
        }
        return masked
    }
}
