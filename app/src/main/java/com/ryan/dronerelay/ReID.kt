package com.ryan.dronerelay

import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Pure-Kotlin appearance fingerprint used to RE-LOCK the same person after the byte-tracker loses them (no Android types, JVM-tested).
 * Recipe — reproducible offline, 54 floats, deterministic:
 *  1. Clamp the detection box to the frame; reject if < 12 px wide, < 24 px tall or < 3% of the frame width ([bigEnough]).
 *  2. Resize the crop to 32 x 64 by nearest-neighbour sampling.
 *  3. RGB -> HSV (H in 0..360, S and V in 0..1; S := 0 when V < 0.08 so near-black pixels carry no hue).
 *  4. Feature layout: [0..35]  hue(12 bins x 30 deg) x saturation(3 bins) histogram over pixels with 0.05 <= V <= 0.98, sum-normalised to 1;
 *     [36..39] mean V of each of 4 horizontal bands; [40..48] mean R,G,B of each of 3 horizontal bands;
 *     [49..51] global mean R,G,B; [52] luminance std (0.299R+0.587G+0.114B); [53] aspect term ((w/h)/1.7 - 1) clipped to -1..1 (person ~1:1.7).
 *  5. L2-normalise the whole vector (zero norm left untouched).
 * [similarity] is MEAN-CENTRED cosine: cos(a - m, b - m) with [center] = offline mean embedding m. Plain cosine of these
 * vectors is compressed toward 1 (all crops share sky/background rows, skin tones, global brightness — the V/RGB band
 * means at [36..51] are near-constant across people), which left the raw scale only (0.925, 0.989) to separate people on
 * the Commons eval set. Subtracting m removes that shared component and re-spreads the range over a usable interval.
 * Re-lock needs >= [matchMin]; below [swapBelow] while chasing = wrong person. Both are on the CENTRED [-1,1] scale.
 */
object ReID {
    // OFFLINE mean embedding m = element-wise mean of 35 embeddings: 33 centre-cropped person photos from the private
    // Wikimedia Commons smoke set (tools/fetch_reid_smoke.py) + the 2 synthetic flat-colour persons from ReidTest.
    // This is a MATCHED PAIR with the [embed] recipe above: if the crop recipe, feature layout or dataset changes,
    // recompute it (ReidEvalTest.dumpMeanEmbedding prints it). Computed 2026-11-10; do not edit by hand.
    @JvmField
    val center: FloatArray = floatArrayOf(
         0.09889f,  0.06856f,  0.03342f,  0.00984f,  0.00849f,  0.01209f,  0.03681f,  0.04101f,  0.03397f,
         0.00452f,  0.00335f,  0.01170f,  0.04225f,  0.03474f,  0.01279f,  0.00444f,  0.00225f,  0.00354f,
         0.01798f,  0.01657f,  0.00141f,  0.00028f,  0.00037f,  0.00252f,  0.01226f,  0.00633f,  0.00318f,
         0.00115f,  0.00678f,  0.00321f,  0.00370f,  0.01002f,  0.00011f,  0.00004f,  0.00001f,  0.00299f,
         0.26971f,  0.26430f,  0.24479f,  0.24800f,  0.24770f,  0.24807f,  0.22931f,  0.22275f,  0.21239f,
         0.20059f,  0.21850f,  0.21440f,  0.20986f,  0.08049f,  0.07057f,  0.07135f,  0.13003f, -0.35314f)

    // Thresholds tuned OFFLINE on the mean-centred scale: 33 Commons photos, HARD same-person augmentation
    // (crop jitter +-8 %, shift +-4 %, scale +-10 %, brightness +-20 %, saturation +-15 %, Gaussian noise
    // sd 3.5/255 clipped +-10/255, 10-25 % edge occlusion strip) vs different-person base crops
    // (ReidEvalTest, run 2026-11-10): same n=165 P05=0.662 P50=0.896; different n=528 P50=-0.032 P95=0.581.
    // Required band [P95_diff+0.04, P05_same-0.02] = [0.621, 0.642] -> matchMin = 0.63: measured false-lock
    // 17/528 different-person pairs (3.2 %), false-reject 7/165 same-person variants (4.2 %) — under the
    // deliberately pessimistic augmentation. swapBelow = matchMin - 0.17 keeps the wrong-person alarm band:
    // different-person P50 is -0.03 so the alarm fires reliably, while the worst same-person variant (0.478)
    // stays above it and is not flagged.
    const val matchMin = 0.63f
    const val swapBelow = 0.46f
    private const val CW = 32
    private const val CH = 64

    /** Is the box big enough for a usable fingerprint? (tiny boxes mostly fingerprint the background). */
    fun bigEnough(frame: RgbFrame, d: Det): Boolean =
        d.w * frame.w >= 12f && d.h * frame.h >= 24f && d.w >= 0.03f

    fun embed(frame: RgbFrame, d: Det): FloatArray? {
        if (!bigEnough(frame, d)) return null
        val x0 = (d.x1 * frame.w).toInt().coerceIn(0, frame.w - 1)
        val x1 = ((d.x2 * frame.w).toInt() - 1).coerceIn(0, frame.w - 1)
        val y0 = (d.y1 * frame.h).toInt().coerceIn(0, frame.h - 1)
        val y1 = ((d.y2 * frame.h).toInt() - 1).coerceIn(0, frame.h - 1)
        if (x1 - x0 + 1 < 12 || y1 - y0 + 1 < 24) return null   // clipped too hard by the frame border

        val hist = FloatArray(36)
        val vSum = DoubleArray(4); val rgbSum = DoubleArray(9)
        var lum = 0.0; var lum2 = 0.0; var nAll = 0
        for (sy in 0 until CH) {
            val y = y0 + (sy * (y1 - y0 + 1)) / CH
            for (sx in 0 until CW) {
                val x = x0 + (sx * (x1 - x0 + 1)) / CW
                val p = frame.argb[y * frame.w + x]
                val r = ((p shr 16) and 0xFF) / 255f; val g = ((p shr 8) and 0xFF) / 255f; val b = (p and 0xFF) / 255f
                val mx = max(r, max(g, b)); val dd = mx - min(r, min(g, b))
                val hue = if (dd < 1e-6f) 0f else when (mx) {
                    r -> (60f * (g - b) / dd + 360f) % 360f
                    g -> 60f * (b - r) / dd + 120f
                    else -> 60f * (r - g) / dd + 240f
                }
                val sat = if (mx < 0.08f) 0f else if (dd < 1e-6f) 0f else dd / mx
                if (mx in 0.05f..0.98f) hist[(hue / 30f).toInt().coerceIn(0, 11) + 12 * (sat * 3f).toInt().coerceIn(0, 2)]++
                vSum[sy * 4 / CH] += mx.toDouble()
                val band = sy * 3 / CH
                rgbSum[band * 3] += r.toDouble(); rgbSum[band * 3 + 1] += g.toDouble(); rgbSum[band * 3 + 2] += b.toDouble()
                val l = 0.299 * r + 0.587 * g + 0.114 * b
                lum += l.toDouble(); lum2 += l.toDouble() * l; nAll++
            }
        }
        val f = FloatArray(54)
        var hSum = 0f
        for (k in 0 until 36) hSum += hist[k]                           // skipped pixels stay 0; the rest sum-normalise to 1
        if (hSum > 0f) for (k in 0 until 36) hist[k] /= hSum
        System.arraycopy(hist, 0, f, 0, 36)
        for (k in 0 until 4) f[36 + k] = (vSum[k] / (CW * CH / 4)).toFloat()
        for (k in 0 until 9) f[40 + k] = (rgbSum[k] / (CW * CH / 3)).toFloat()
        f[49] = ((rgbSum[0] + rgbSum[1] + rgbSum[2]) / (3.0 * CW * CH)).toFloat()
        f[50] = ((rgbSum[3] + rgbSum[4] + rgbSum[5]) / (3.0 * CW * CH)).toFloat()
        f[51] = ((rgbSum[6] + rgbSum[7] + rgbSum[8]) / (3.0 * CW * CH)).toFloat()
        val mLum = lum / nAll
        f[52] = sqrt(max(0.0, lum2 / nAll - mLum * mLum)).toFloat()
        f[53] = ((d.w / max(d.h, 1e-6f)) / 1.7f - 1f).coerceIn(-1f, 1f)
        var norm = 0f
        for (x in f) norm += x * x
        norm = sqrt(norm)
        if (norm > 1e-9f) for (k in f.indices) f[k] /= norm
        return f
    }

    /**
     * Mean-centred cosine similarity: dot(a-m, b-m) / (||a-m|| ||b-m||) with [center] = m. Works on raw
     * (un-normalised) inputs. Falls back to plain cosine if a centred vector has zero norm (e == m exactly).
     * Callers (Behaviors re-lock / wrong-person alarm) treat the result on the CENTRED [-1,1] scale.
     */
    fun similarity(a: FloatArray, b: FloatArray): Float {
        if (a.size != b.size || a.size != center.size) return -1f
        var dot = 0.0; var na = 0.0; var nb = 0.0
        for (i in a.indices) {
            val da = a[i] - center[i]; val db = b[i] - center[i]
            dot += da * db; na += da * da; nb += db * db
        }
        if (na <= 0.0 || nb <= 0.0) {                       // degenerate: someone embedded exactly at the mean
            var pd = 0.0; var pa = 0.0; var pb = 0.0
            for (i in a.indices) { pd += a[i] * b[i]; pa += a[i] * a[i]; pb += b[i] * b[i] }
            if (pa <= 0.0 || pb <= 0.0) return 0f
            return (pd / (sqrt(pa) * sqrt(pb))).toFloat().coerceIn(-1f, 1f)
        }
        return (dot / (sqrt(na) * sqrt(nb))).toFloat().coerceIn(-1f, 1f)
    }
}
