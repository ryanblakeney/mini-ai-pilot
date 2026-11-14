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
    // recompute it (ReidEvalTest.dumpMeanEmbedding prints it). Recomputed 2026-11-11 after the f[49..51] global-RGB fix; do not edit by hand.
    private val center: FloatArray = floatArrayOf(
         0.09307f,  0.06436f,  0.03141f,  0.00923f,  0.00797f,  0.01137f,  0.03458f,  0.03844f,  0.03204f,
         0.00423f,  0.00315f,  0.01110f,  0.03996f,  0.03265f,  0.01198f,  0.00416f,  0.00210f,  0.00332f,
         0.01691f,  0.01557f,  0.00132f,  0.00026f,  0.00035f,  0.00236f,  0.01162f,  0.00594f,  0.00298f,
         0.00108f,  0.00657f,  0.00303f,  0.00348f,  0.00952f,  0.00010f,  0.00004f,  0.00001f,  0.00281f,
         0.25323f,  0.24818f,  0.22973f,  0.23256f,  0.23241f,  0.23280f,  0.21501f,  0.20889f,  0.19924f,
         0.18815f,  0.20476f,  0.20097f,  0.19689f,  0.21515f,  0.21080f,  0.19982f,  0.12212f, -0.33244f)

    // Thresholds tuned OFFLINE on the mean-centred scale: 33 Commons photos, HARD same-person augmentation
    // (crop jitter +-8 %, shift +-4 %, scale +-10 %, brightness +-20 %, saturation +-15 %, Gaussian noise
    // sd 3.5/255 clipped +-10/255, 10-25 % edge occlusion strip) vs different-person base crops
    // (ReidEvalTest, run 2026-11-11 after the f[49..51] global-RGB fix): same n=165 P05=0.666 P50=0.896;
    // different n=528 P50=-0.024 P95=0.578. Required band [P95_diff+0.04, P05_same-0.02] = [0.618, 0.646]
    // -> matchMin = 0.63: measured false-lock 14/528 different-person pairs (2.7 %), false-reject 7/165
    // same-person variants (4.2 %) - under the deliberately pessimistic augmentation.
    // swapBelow = matchMin - 0.17 keeps the wrong-person alarm band:
    // different-person P50 is -0.02 so the alarm fires reliably, while the worst same-person variant (0.483)
    // stays above it and is not flagged.
    const val matchMin = 0.63f
    const val swapBelow = 0.46f

    // ---- deep re-ID (OSNet x1.0, 512-d, L2-normalised; ReIdNet in Perception.kt) - Claude Code 2026-11-13 ----
    // Ryan's bench test: the colour fingerprint re-locked onto 4 different people in 13 s. Measured on Market-1501 TEST
    // identities, cross-camera, gallery of 4 crops (tools/reid_onnx/eval_market.py): colour fingerprint accepts 8.6 % of
    // true returns at a 1 % impostor rate; OSNet x1.0 (MSMT17+Duke+CUHK03 weights) accepts 75 % (x0.25: 63 %).
    // Impostor max-cosine P50 0.50 / P99 0.715 / P99.9 0.81; same person P05 0.62 / P50 0.77.
    // deepMatchMin = the 1 % single-frame impostor point; TargetIdentity then needs 3 consecutive embeddings + a margin
    // over every other person in view + over known bystanders, so a wrong lock needs three 1-in-100 events in a row.
    const val DEEP_DIM = 512
    const val deepMatchMin = 0.72f
    const val deepSwapBelow = 0.45f
    const val deepAddMin = 0.60f
    fun isDeep(e: FloatArray) = e.size == DEEP_DIM
    fun matchMinFor(e: FloatArray) = if (isDeep(e)) deepMatchMin else matchMin
    fun swapBelowFor(e: FloatArray) = if (isDeep(e)) deepSwapBelow else swapBelow
    fun addMinFor(e: FloatArray) = if (isDeep(e)) deepAddMin else 0.50f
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
        f[49] = ((rgbSum[0] + rgbSum[3] + rgbSum[6]) / (CW * CH)).toFloat()  // global mean R
        f[50] = ((rgbSum[1] + rgbSum[4] + rgbSum[7]) / (CW * CH)).toFloat()  // global mean G
        f[51] = ((rgbSum[2] + rgbSum[5] + rgbSum[8]) / (CW * CH)).toFloat()  // global mean B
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
        if (a.size == DEEP_DIM && b.size == DEEP_DIM) {      // deep embeddings are L2-normalised: cosine = dot product
            var d = 0f
            for (i in 0 until DEEP_DIM) d += a[i] * b[i]
            return d.coerceIn(-1f, 1f)
        }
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
