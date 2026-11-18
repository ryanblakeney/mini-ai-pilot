package com.ryan.dronerelay.live

import java.util.Locale
import kotlin.math.abs

/**
 * MS-7 (shadow fuse): the phone now keeps INDEPENDENT scale estimators — GROUND pairs (flat-ground height), PARALLAX pairs (PARALLAX-2,
 * metric from velocity) and MODEL (a metric-capable depth model's own per-pixel claim; null on today's relative-only phone model).
 * Each source is fitted separately on its (disp, 1/z) pairs; its claim about the frame is the scale scalar
 *     s_i = fit.zOf(dRef)     — the metres this source claims at the frame's reference disparity dRef (median of the frame).
 * Fuse: median of the active s_i, keep the sources agreeing within 15 % (inclusive), refit on the pooled pairs of the AGREED sources only.
 * >= 2 active sources with nobody agreeing -> UNSCALED this frame (MS-0 showed a single metric claim can be scene-driven garbage: W1
 * anchor/true bias 0.341 — the gate must reject exactly that, so an outlier claim alone never scales the map).
 *
 * Unit note: s_i = "metres claimed at this frame's median disparity" — comparable ACROSS sources, NOT comparable to MS-0's
 * m/COLMAP-unit numbers; never report the two together as equal.
 * SHADOW ONLY: nothing here feeds the grid or any control path; LiveMapper consumes the fused fit exactly as before. Pure Kotlin, JVM-tested.
 */
data class SourceFit(val source: String, val fit: AffineFit?, val pairs: Int)

/** One frame's fuse verdict. json() is the REC-1 "sf" line: nulls stay JSON null; chosen/agree = +-joined source names sorted alphabetically. */
data class ScaleDecision(
    val tMs: Long,
    val sGround: Float?, val sParallax: Float?, val sModel: Float?,
    val chosen: String,
    val sFused: Float?,
    val agreed: List<String>,
    val unscaled: Boolean,
) {
    fun json(): String =
        """{"k":"sf","t":$tMs,"sg":${fmtOpt(sGround)},"sp":${fmtOpt(sParallax)},"sm":${fmtOpt(sModel)},"s":${fmtOpt(sFused)},""" +
            """"chosen":"$chosen","agree":"${agreed.sorted().joinToString("+")}","unscaled":$unscaled}"""
}

private fun fmtOpt(x: Float?): String = if (x == null || !x.isFinite()) "null" else String.format(Locale.US, "%.3f", x)

object ScaleFuse {
    const val AGREEMENT = 0.15f          // inclusive: |s_i - sMed| <= 0.15 * sMed agrees
    const val DREF_STRIDE = 16           // dRef = median of disp subsampled every 16th pixel (~7k values at 448x252)
    const val GROUND = "ground"; const val PARALLAX = "parallax"; const val MODEL = "model"

    /** The frame's reference disparity: median of the frame every 16th pixel. NaN when the frame has no finite value (everything then inactive). */
    fun dRef(disp: FloatArray): Float {
        val s = ArrayList<Float>(disp.size / DREF_STRIDE + 1)
        var i = 0
        while (i < disp.size) { val d = disp[i]; if (d.isFinite()) s += d; i += DREF_STRIDE }
        return if (s.isEmpty()) Float.NaN else AffineDepth.median(s)
    }

    /**
     * Fuse one frame. active = source with a valid fit whose claim s_i = fit.zOf(dRef) is finite and > 0 (invalid fit / +Inf claim = inactive).
     * 1 active source -> used as-is. >= 2 active: sMed = median(s_i), agreed = {s_i : |s_i - sMed| <= AGREEMENT * sMed}; empty agreed ->
     * UNSCALED. The fused fit itself is refitted by the caller over the pooled agreed pairs ([pooledFit] — LiveMapper); a null pooled
     * fit (or a non-finite s at dRef) is likewise UNSCALED. The decision always logs every active s_i, agreed or not.
     */
    fun fuse(sources: List<SourceFit>, dRef: Float, tMs: Long, pooledFit: (agreed: List<String>) -> AffineFit?): ScaleDecision {
        val s = HashMap<String, Float>()
        if (dRef.isFinite()) for (src in sources) {
            val f = src.fit ?: continue
            val si = f.zOf(dRef)
            if (si.isFinite() && si > 0f) s[src.source] = si
        }
        fun decision(agreed: List<String>, sFused: Float?): ScaleDecision = ScaleDecision(
            tMs, s[GROUND], s[PARALLAX], s[MODEL],
            if (agreed.isEmpty() || sFused == null) "none" else agreed.sorted().joinToString("+"),
            sFused, agreed, unscaled = sFused == null)
        if (s.isEmpty()) return decision(emptyList(), null)
        val agreed = if (s.size == 1) s.keys.toList() else {
            val med = AffineDepth.median(s.values.toList())
            s.filter { abs(it.value - med) <= AGREEMENT * med }.keys.sorted()
        }
        if (agreed.isEmpty()) return decision(emptyList(), null)          // >= 2 active, nobody agrees: no scale this frame
        val pooled = pooledFit(agreed) ?: return decision(agreed, null)  // they agree but the pooled refit failed: honestly unscaled
        val sFused = pooled.zOf(dRef)
        return decision(agreed, if (sFused.isFinite() && sFused > 0f) sFused else null)
    }
}
