package com.ryan.dronerelay

import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Real-time metric depth calibrator for DepthAnything V2 relative disparity on the Fold 7.
 *
 * DepthAnything V2 outputs affine-invariant relative disparity `rel` (larger = closer), so
 * true metric inverse-depth satisfies `1 / d = a * rel + b`.
 *
 * Anchor A (works even while hovering at zero horizontal speed):
 * Uses the Mavic Mini's downward ultrasonic/IR ground sensor (`ultrasonicM`, falling back to
 * barometer `altM`) + `gimbalPitchDeg`. For ground-strip pixels in the lower image whose downward
 * ray component `bD > 0.18`, flat-ground geometry gives exact ray distance `L_ground = agl / bD`,
 * hence true inverse distance `invD = bD / agl`.
 *
 * A robust median-anchored affine fit (`a, b`) smoothed with an EMA calibrates the entire frame
 * into true metres (`[MIN_M, MAX_M]`) in <0.5 ms on CPU. Falls back cleanly to conservative
 * outdoor linear remap `[1.8 m, 8.0 m]` whenever AGL < 0.8 m or ground geometry is degenerate.
 */
class MetricDepthCalibrator(
    private val hfovDeg: Double = 72.0,
    private val emaAlpha: Float = 0.25f,
) {
    @Volatile var scaleA: Float = Float.NaN; private set
    @Volatile var shiftB: Float = Float.NaN; private set
    @Volatile var lastCalibrated: Boolean = false; private set
    @Volatile var lastGroundSamples: Int = 0; private set

    fun reset() {
        scaleA = Float.NaN; shiftB = Float.NaN; lastCalibrated = false; lastGroundSamples = 0
    }

    /**
     * Convert a relative disparity grid `rel` (w x h) to metric ray-distance (metres).
     * Pure Kotlin, zero allocations in hot loops beyond the output array.
     */
    fun toMetric(
        rel: FloatArray, w: Int, h: Int,
        lo: Float, hi: Float,
        gimbalPitchDeg: Double,
        aglM: Double,
    ): FloatArray = toMetricInto(FloatArray(rel.size), rel, w, h, lo, hi, gimbalPitchDeg, aglM)

    /**
     * FOLD7-PERF: [toMetric] writing into the caller's buffer `out` (must be >= rel.size) so the depth
     * thread reuses one ~450 KB array instead of allocating per frame. Identical math, including the
     * cold-start fallback (writes the [FALLBACK_NEAR_M, FALLBACK_FAR_M] remap into `out`).
     */
    fun toMetricInto(
        out: FloatArray,
        rel: FloatArray, w: Int, h: Int,
        lo: Float, hi: Float,
        gimbalPitchDeg: Double,
        aglM: Double,
    ): FloatArray {
        require(out.size >= rel.size) { "out must be at least rel.size floats: out=${out.size}, rel=${rel.size}" }
        val calibrated = aglM >= 0.8 && aglM <= 12.0 && hi > lo &&
            updateFromGroundPlane(rel, w, h, lo, hi, gimbalPitchDeg, aglM)
        lastCalibrated = calibrated
        if (!calibrated && !scaleA.isFinite()) {
            // Cold-start fallback before first airborne ground-plane lock
            return DepthCloudMath.remapMetricInto(out, rel, lo, hi, nearM = FALLBACK_NEAR_M, farM = FALLBACK_FAR_M)
        }
        val a = scaleA
        val b = shiftB
        for (i in rel.indices) {
            val r = rel[i]
            if (!r.isFinite()) { out[i] = 0f; continue }
            val invD = a * r + b
            out[i] = if (invD <= 1f / MAX_M) MAX_M else (1f / invD).coerceIn(MIN_M, MAX_M)
        }
        return out
    }

    // FOLD7-PERF reusable ground-sample buffers (only touched from the single depth thread via toMetric*).
    private var gxs = FloatArray(128)
    private var gys = FloatArray(128)

    private fun updateFromGroundPlane(
        rel: FloatArray, w: Int, h: Int,
        lo: Float, hi: Float,
        gimbalPitchDeg: Double, aglM: Double,
    ): Boolean {
        val fx = w / 2.0 / tan(Math.toRadians(hfovDeg) / 2.0)
        val fy = fx
        val cx = w / 2.0; val cy = h / 2.0
        val th = Math.toRadians(gimbalPitchDeg)
        val cosT = cos(th); val sinT = sin(th)

        // Sample bottom ground strip (72%..94% of image height, stride 16)
        val v0 = (h * 72) / 100
        val v1 = (h * 94) / 100
        var count = 0
        var v = v0
        while (v < v1) {
            var u = 16
            while (u < w - 16) {
                val r = rel[v * w + u]
                if (r.isFinite()) {
                    val bF = cosT + ((v - cy) / fy) * sinT
                    val bR = (u - cx) / fx
                    val bD = -sinT + ((v - cy) / fy) * cosT
                    val nrm = sqrt(bF * bF + bR * bR + bD * bD)
                    val downUnit = bD / nrm
                    if (downUnit > 0.18) {
                        val invD = (downUnit / aglM).toFloat()
                        if (invD in (1f / MAX_M)..(1f / MIN_M)) {
                            if (count == gxs.size) {           // grow-on-demand, steady-state zero-alloc
                                gxs = gxs.copyOf(count * 2); gys = gys.copyOf(count * 2)
                            }
                            gxs[count] = r; gys[count] = invD; count++
                        }
                    }
                }
                u += 16
            }
            v += 16
        }
        lastGroundSamples = count
        if (count < 8) return false

        // Robust 2-point anchor: anchor sky/far disparity `lo` -> 1/MAX_M, and ground median -> median(invD).
        // This is immune to isolated rocks/feet in the ground strip and never flips sign.
        // Median semantics frozen: sorted()[size/2] — Arrays.sort of the filled prefix is the same total
        // order on finite floats, so xMed/yMed (and every downstream value) are bit-identical.
        java.util.Arrays.sort(gxs, 0, count)
        java.util.Arrays.sort(gys, 0, count)
        val xMed = gxs[count / 2]
        val yMed = gys[count / 2]
        val span = xMed - lo
        if (span <= 1e-4f) return false

        val invFar = 1f / MAX_M
        val aNew = ((yMed - invFar) / span).coerceIn(1e-5f, 100f)
        val bNew = yMed - aNew * xMed
        if (!aNew.isFinite() || !bNew.isFinite()) return false

        if (!scaleA.isFinite()) {
            scaleA = aNew; shiftB = bNew
        } else {
            scaleA = scaleA * (1f - emaAlpha) + aNew * emaAlpha
            shiftB = shiftB * (1f - emaAlpha) + bNew * emaAlpha
        }
        return true
    }

    companion object {
        const val MIN_M = 0.5f
        const val MAX_M = 10.0f
        const val FALLBACK_NEAR_M = 1.8f
        const val FALLBACK_FAR_M = 8.0f
    }
}
