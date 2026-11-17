package com.ryan.dronerelay.live

import kotlin.math.abs
import kotlin.math.sqrt

/**
 * INT-1 (0.14.0-field): turn the phone's RELATIVE depth model (Depth Anything V2 Small output = disparity-like, larger = closer, unknown
 * scale AND shift) into metres. True inverse planar depth is modelled as an affine function of the model output:
 *     1 / z  =  a * disp + b            (a > 0)
 * fitted robustly (Theil-Sen) from pairs of (model output, true 1/z) at pixels where we know the truth:
 *  - GROUND pairs: rays that hit the flat ground below the aircraft, range = height / sin(dip), height from the ultrasonic sensor
 *  - PARALLAX pairs: PARALLAX-2 triangulated points (metric from the DJI velocity integrated over the window)
 * Pure Kotlin, no Android, JVM-tested.
 */
data class DispPair(val disp: Float, val invZ: Float)

data class AffineFit(val a: Float, val b: Float, val n: Int, val relResid: Float, val tMs: Long) {
    /** Planar depth in metres for a model output; +Inf = "no return / too far" (inverse depth below 1/[MAX_Z_M]). */
    fun zOf(disp: Float): Float {
        val inv = a * disp + b
        return if (!(inv > 1f / MAX_Z_M)) Float.POSITIVE_INFINITY else 1f / inv
    }
    companion object { const val MAX_Z_M = 120f }
}

object AffineDepth {
    const val MIN_PAIRS = 20
    const val MAX_REL_RESID = 0.35f

    /** Robust affine fit; null when there is not enough, too noisy or implausible (a <= 0) data. Deterministic (seeded). */
    fun fit(pairs: List<DispPair>, nowMs: Long, seed: Long = 7L, maxSlopes: Int = 600): AffineFit? {
        val p = pairs.filter { it.disp.isFinite() && it.invZ.isFinite() && it.invZ > 0f }
        if (p.size < MIN_PAIRS) return null
        val dmin = p.minOf { it.disp }; val dmax = p.maxOf { it.disp }
        val span = dmax - dmin
        if (!(span > 1e-3f)) return null
        val rnd = java.util.Random(seed)
        val slopes = ArrayList<Float>(maxSlopes)
        var tries = 0
        while (slopes.size < maxSlopes && tries < maxSlopes * 6) {
            tries++
            val i = rnd.nextInt(p.size); val j = rnd.nextInt(p.size)
            val dd = p[j].disp - p[i].disp
            if (abs(dd) < 0.08f * span) continue                       // pairs too close in disparity say nothing about the slope
            slopes += (p[j].invZ - p[i].invZ) / dd
        }
        if (slopes.size < 20) return null
        val a = median(slopes)
        if (!(a > 0f) || !a.isFinite()) return null
        val b = median(p.map { it.invZ - a * it.disp })
        val res = p.map { abs(it.invZ - (a * it.disp + b)) }
        val medInv = median(p.map { it.invZ })
        val rel = median(res) / maxOf(medInv, 1e-4f)
        if (!(rel <= MAX_REL_RESID)) return null
        return AffineFit(a, b, p.size, rel, nowMs)
    }

    fun median(v: List<Float>): Float { val s = v.sorted(); val n = s.size; return if (n % 2 == 1) s[n / 2] else 0.5f * (s[n / 2 - 1] + s[n / 2]) }

    /** sqrt(1 + u^2 + v^2): planar depth z -> range along the ray (slant) multiplier for normalised image coords (u, v). */
    fun slantFactor(u: Float, v: Float): Float = sqrt(1f + u * u + v * v)
}

/**
 * Keeps the fit alive between measurements: smooths a and b (EMA) while measurements agree, ignores one-off outliers (a new fit
 * far from the smoothed one must repeat before it is believed), and expires an old fit so a stale scale never maps the world.
 */
class ScaleTracker(private val alpha: Float = 0.35f, private val maxAgeMs: Long = 10_000L, private val outlierRatio: Float = 1.6f) {
    @Volatile var current: AffineFit? = null; private set
    private var candidate: AffineFit? = null
    var accepted = 0; private set
    var rejected = 0; private set

    fun update(f: AffineFit?, nowMs: Long): AffineFit? {
        if (f != null) {
            val c = current
            if (c == null) { current = f; accepted++ }
            else {
                val ratio = f.a / c.a
                if (ratio in (1f / outlierRatio)..outlierRatio) { current = AffineFit(c.a + alpha * (f.a - c.a), c.b + alpha * (f.b - c.b), f.n, f.relResid, f.tMs); candidate = null; accepted++ }
                else {
                    val cand = candidate
                    if (cand != null && (f.a / cand.a) in (1f / 1.25f)..1.25f) { current = f; candidate = null; accepted++ }   // seen twice: believe it
                    else { candidate = f; rejected++ }
                }
            }
        }
        val c = current
        if (c != null && nowMs - c.tMs > maxAgeMs) current = null
        return current
    }
}
