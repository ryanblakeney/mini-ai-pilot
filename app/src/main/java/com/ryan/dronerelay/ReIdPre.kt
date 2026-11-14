package com.ryan.dronerelay

/**
 * Crop -> network input for [ReIdNet], pure Kotlin so it is JVM-tested: clamp the box to the frame, bilinear-resize to
 * 128 x 256 (W x H), RGB, ImageNet mean/std, CHW float array. Matches tools/reid_onnx (PIL bilinear resize + the same
 * normalisation), which is what the thresholds in [ReID] were measured with.
 */
object ReIdPre {
    const val W = 128
    const val H = 256
    private val mean = floatArrayOf(0.485f, 0.456f, 0.406f)
    private val std = floatArrayOf(0.229f, 0.224f, 0.225f)

    fun cropChw(f: RgbFrame, d: Det, reuse: FloatArray? = null): FloatArray? {
        if (!ReID.bigEnough(f, d)) return null
        val x0 = (d.x1 * f.w).coerceIn(0f, f.w - 1f); val x1 = (d.x2 * f.w).coerceIn(0f, f.w.toFloat())
        val y0 = (d.y1 * f.h).coerceIn(0f, f.h - 1f); val y1 = (d.y2 * f.h).coerceIn(0f, f.h.toFloat())
        val cw = x1 - x0; val ch = y1 - y0
        if (cw < 12f || ch < 24f) return null
        val plane = W * H
        val out = if (reuse != null && reuse.size == 3 * plane) reuse else FloatArray(3 * plane)
        for (y in 0 until H) {
            val sy = (y0 + (y + 0.5f) * ch / H - 0.5f).coerceIn(0f, f.h - 1f)
            val ya = sy.toInt(); val yb = minOf(ya + 1, f.h - 1); val fy = sy - ya
            for (x in 0 until W) {
                val sx = (x0 + (x + 0.5f) * cw / W - 0.5f).coerceIn(0f, f.w - 1f)
                val xa = sx.toInt(); val xb = minOf(xa + 1, f.w - 1); val fx = sx - xa
                val p00 = f.argb[ya * f.w + xa]; val p01 = f.argb[ya * f.w + xb]; val p10 = f.argb[yb * f.w + xa]; val p11 = f.argb[yb * f.w + xb]
                val i = y * W + x
                for (c in 0 until 3) {
                    val sh = 16 - 8 * c
                    val v = (((p00 shr sh) and 0xFF) * (1 - fx) + ((p01 shr sh) and 0xFF) * fx) * (1 - fy) +
                            (((p10 shr sh) and 0xFF) * (1 - fx) + ((p11 shr sh) and 0xFF) * fx) * fy
                    out[c * plane + i] = (v / 255f - mean[c]) / std[c]
                }
            }
        }
        return out
    }
}
