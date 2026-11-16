package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.tan
import kotlin.random.Random

/**
 * Global camera motion between two consecutive frames as a similarity transform (shift + small rotation + scale)
 * about the FRAME CENTRE, in NORMALISED image coords (x right, y DOWN, 0..1). dx/dy are the shift SCENE CONTENT
 * undergoes on screen: pan right (yaw +) slides content LEFT (dx < 0); gimbal tilt-up (pitch +) slides content DOWN
 * (dy > 0). The tracker applies this to a lost track's predicted box: the camera moved, so the expected person
 * position moved with the background.
 *
 * [inliers] = RANSAC support when source == Flow (else 0). source == None is the identity (CameraMotion.NONE).
 */
data class CamMotion(
    val dx: Double, val dy: Double,
    val sinRot: Double, val cosRot: Double,
    val scale: Double,
    val inliers: Int,
    val source: Source,
) {
    enum class Source { Flow, Telemetry, None }

    /** Map a point from the previous frame to the current frame: rotate/scale about the frame centre, then shift. */
    fun mapPoint(x: Double, y: Double): Pair<Double, Double> {
        val rx = x - 0.5; val ry = y - 0.5
        val s = scale
        return Pair(cosRot * s * rx - sinRot * s * ry + 0.5 + dx, sinRot * s * rx + cosRot * s * ry + 0.5 + dy)
    }

    companion object {
        val NONE = CamMotion(0.0, 0.0, 0.0, 1.0, 1.0, 0, Source.None)

        /**
         * Telemetry prior for when the image has no trackable texture: under the linear pinhole model an angle
         * change of fov radians moves content across one frame width, so dx = -dyaw_rad / (2*tan(hFOV/2)) and
         * dy = +dpitch_rad / (2*tan(vFOV/2)). Rotation/scale stay identity — telemetry gives no roll-rate signal.
         */
        fun fromRates(yawRateDegS: Double, gimbalPitchRateDegS: Double, dtMs: Long,
                      fovDegHorizontal: Double = 72.0, fovDegVertical: Double = 44.0): CamMotion {
            if (dtMs <= 0L) return NONE
            val dt = dtMs / 1000.0
            val dx = -Math.toRadians(yawRateDegS * dt) / (2.0 * tan(Math.toRadians(fovDegHorizontal) / 2.0))
            val dy = Math.toRadians(gimbalPitchRateDegS * dt) / (2.0 * tan(Math.toRadians(fovDegVertical) / 2.0))
            return CamMotion(dx, dy, 0.0, 1.0, 1.0, 0, Source.Telemetry)
        }
    }
}

/**
 * Pure-Kotlin optical-flow camera-motion estimator (NO OpenCV, NO android.*, JVM-tested). Pipeline per frame pair:
 *  1. downsample both ARGB frames to gray at working res (max side ~240 px), s x s box average,
 *  2. seed a grid of feature points, keep those with real local contrast (7x7 max-min gray >= MIN_CONTRAST),
 *  3. track each point in the new frame by 5x5 SAD template match, two-stage search (coarse +-12 step 2, fine +-2),
 *  4. RANSAC a similarity transform over the correspondences (inlier tol 1.5 px at working res), least-squares
 *     refit on the correspondences,
 *  5. fewer than 10 inliers (sky, blur, low texture) -> telemetry prior via [CamMotion.fromRates].
 * Motion is measured FROM THE PREVIOUS FRAME, so a per-frame pan beyond the +-14 px search window at working res
 * under-reports; the fallback on low inliers keeps the estimate sane when texture dies mid-burst.
 * Cost is a few ms per 640x360 frame pair on one core; measured in CamMotionTest (bound 150 ms at 480x270).
 */
object CameraMotion {
    private const val WORK_MAX = 240        // longest working-res side after downsampling
    private const val TPL = 2               // template half-size -> 5x5 SAD
    private const val COARSE_R = 12
    private const val COARSE_STEP = 2
    private const val FINE_R = 2
    private const val INLIER_TOL = 1.5      // px at working res
    private const val MIN_INLIERS = 10
    private const val GRID_COLS = 16
    private const val GRID_ROWS = 9
    private const val MIN_CONTRAST = 24     // 7x7 max-min gray levels needed to seed a point
    private const val MAX_SAD = 25 * 22     // whole-template SAD a correspondence must beat (mean 22/px)
    private const val RANSAC_ITERS = 100

    /** Similarity model q = s*R*(p - c) + c + t about frame centre c. */
    private class Sim(var s: Double, var cos: Double, var sin: Double, var tx: Double, var ty: Double) {
        fun mapX(x: Double, y: Double, cx: Double, cy: Double) = cos * s * (x - cx) - sin * s * (y - cy) + cx + tx
        fun mapY(x: Double, y: Double, cx: Double, cy: Double) = sin * s * (x - cx) + cos * s * (y - cy) + cy + ty
    }

    /** One gray frame at working resolution (public so a caller can cache the previous frame's gray). */
    class Gray(val w: Int, val h: Int, val px: IntArray)

    fun estimate(prev: RgbFrame, cur: RgbFrame, yawRateDegS: Double = 0.0, gimbalPitchRateDegS: Double = 0.0,
                 fovDegHorizontal: Double = 72.0, fovDegVertical: Double = 44.0): CamMotion =
        estimateGray(gray(prev), gray(cur), cur.tMs - prev.tMs, yawRateDegS, gimbalPitchRateDegS, fovDegHorizontal, fovDegVertical)

    /** Same pipeline on already-downsampled frames (PerceptionEngine caches the previous gray). */
    fun estimateGray(prev: Gray, cur: Gray, dtMs: Long, yawRateDegS: Double = 0.0, gimbalPitchRateDegS: Double = 0.0,
                     fovDegHorizontal: Double = 72.0, fovDegVertical: Double = 44.0): CamMotion {
        val fallback = CamMotion.fromRates(yawRateDegS, gimbalPitchRateDegS, max(dtMs, 1L), fovDegHorizontal, fovDegVertical)
        if (prev.w != cur.w || prev.h != cur.h || prev.w < 64 || prev.h < 48) return fallback
        val w = cur.w; val h = cur.h
        val corr = trackPoints(prev, cur)
        if (corr.size / 4 < MIN_INLIERS) return fallback
        val m = ransac(corr, w, h) ?: return fallback
        val n = countInliers(corr, m, w, h)
        if (n < MIN_INLIERS) return fallback
        val f = refit(corr, m, w, h) ?: m
        return CamMotion(f.tx / w, f.ty / h, f.sin, f.cos, f.s, n, CamMotion.Source.Flow)
    }

    /** ARGB -> gray at working res, s x s box average (s so the longest side <= WORK_MAX). */
    fun gray(f: RgbFrame): Gray {
        val s = max(1, ceil(max(f.w, f.h).toDouble() / WORK_MAX).toInt())
        val w = max(1, f.w / s); val h = max(1, f.h / s)
        val px = IntArray(w * h)
        for (y in 0 until h) {
            val y0 = y * s; val y1 = min(y0 + s, f.h)
            for (x in 0 until w) {
                val x0 = x * s; val x1 = min(x0 + s, f.w)
                var sum = 0; var n = 0
                var yy = y0
                while (yy < y1) {
                    var xx = x0
                    val row = yy * f.w
                    while (xx < x1) {
                        val p = f.argb[row + xx]
                        sum += (((p shr 16) and 0xFF) * 77 + ((p shr 8) and 0xFF) * 150 + (p and 0xFF) * 29) shr 8   // integer luma
                        n++; xx++
                    }
                    yy++
                }
                px[y * w + x] = if (n > 0) sum / n else 0
            }
        }
        return Gray(w, h, px)
    }

    /** Correspondences packed 4 floats: prev.x, prev.y, cur.x, cur.y (working-res pixels). */
    private fun trackPoints(a: Gray, b: Gray): FloatArray {
        val w = a.w; val h = a.h
        val m = COARSE_R + FINE_R + TPL + 1                    // border where the search cannot stay in frame
        if (w <= 2 * m || h <= 2 * m) return FloatArray(0)
        val out = ArrayList<Float>(GRID_COLS * GRID_ROWS * 4)
        for (iy in 0 until GRID_ROWS) {
            val py = m + iy * (h - 2 * m - 1) / (GRID_ROWS - 1)
            for (ix in 0 until GRID_COLS) {
                val px = m + ix * (w - 2 * m - 1) / (GRID_COLS - 1)
                if (contrast(a.px, w, h, px, py) >= MIN_CONTRAST) {
                    val q = matchTemplate(a, b, px, py) ?: continue
                    out += px.toFloat(); out += py.toFloat(); out += q[0]; out += q[1]
                }
            }
        }
        val arr = FloatArray(out.size)
        for (i in out.indices) arr[i] = out[i]
        return arr
    }

    private fun contrast(g: IntArray, w: Int, h: Int, x: Int, y: Int): Int {
        var lo = 255; var hi = 0
        for (dy in -3..3) {
            val yy = y + dy; if (yy < 0 || yy >= h) continue
            for (dx in -3..3) {
                val xx = x + dx; if (xx < 0 || xx >= w) continue
                val v = g[yy * w + xx]; if (v < lo) lo = v; if (v > hi) hi = v
            }
        }
        return hi - lo
    }

    /** Two-stage SAD search of the 5x5 template centred at (px,py) in frame a, inside frame b. Returns (qx,qy). */
    private fun matchTemplate(a: Gray, b: Gray, px: Int, py: Int): FloatArray? {
        var bx = px; var by = py; var best = sad(a, b, px, py, px, py)
        var dy = -COARSE_R
        while (dy <= COARSE_R) {
            var dx = -COARSE_R
            while (dx <= COARSE_R) {
                val s = sad(a, b, px, py, px + dx, py + dy)
                if (s < best) { best = s; bx = px + dx; by = py + dy }
                dx += COARSE_STEP
            }
            dy += COARSE_STEP
        }
        dy = -FINE_R
        while (dy <= FINE_R) {
            var dx = -FINE_R
            while (dx <= FINE_R) {
                val s = sad(a, b, px, py, bx + dx, by + dy)
                if (s < best) { best = s; bx = px + dx; by = py + dy }
                dx++
            }
            dy++
        }
        if (best > MAX_SAD) return null                        // no decent match: drop the point (moving person, edge, ...)
        return floatArrayOf(bx.toFloat(), by.toFloat())
    }

    private fun sad(a: Gray, b: Gray, ax: Int, ay: Int, bx: Int, by: Int): Int {
        if (bx - TPL < 0 || by - TPL < 0 || bx + TPL >= b.w || by + TPL >= b.h) return Int.MAX_VALUE / 4
        var sum = 0
        for (dy in -TPL..TPL) {
            val ra = (ay + dy) * a.w; val rb = (by + dy) * b.w
            for (dx in -TPL..TPL) sum += abs(a.px[ra + ax + dx] - b.px[rb + bx + dx])
        }
        return sum
    }

    private fun ransac(corr: FloatArray, w: Int, h: Int): Sim? {
        val n = corr.size / 4
        if (n < MIN_INLIERS) return null
        val rnd = Random(0x5EEDL)                              // fixed seed: deterministic tests
        var bestSim: Sim? = null; var bestN = 0
        for (iter in 0 until RANSAC_ITERS) {
            val i = rnd.nextInt(n); var j = rnd.nextInt(n - 1); if (j >= i) j++   // two distinct correspondences
            val m = fit2(corr, i, j, w, h) ?: continue
            val c = countInliers(corr, m, w, h)
            if (c > bestN) { bestN = c; bestSim = m }
        }
        return if (bestN >= MIN_INLIERS) bestSim else null
    }

    /** Minimal similarity solve from two correspondences with sanity guards (a pan is small, zoom ~1, rot < ~28 deg). */
    private fun fit2(corr: FloatArray, i: Int, j: Int, w: Int, h: Int): Sim? {
        val vx = (corr[j * 4] - corr[i * 4]).toDouble(); val vy = (corr[j * 4 + 1] - corr[i * 4 + 1]).toDouble()
        val nv = hypot(vx, vy)
        if (nv < 6.0) return null                              // points too close: angle undefined
        val dx = (corr[j * 4 + 2] - corr[i * 4 + 2]).toDouble(); val dyp = (corr[j * 4 + 3] - corr[i * 4 + 3]).toDouble()
        val nw = hypot(dx, dyp)
        if (nw < 1e-6) return null
        val s = nw / nv
        if (s < 0.75 || s > 1.3) return null                   // implausible zoom between frames
        var cos = (vx * dx + vy * dyp) / (nv * nw)
        var sin = (vx * dyp - vy * dx) / (nv * nw)
        val r = hypot(cos, sin); cos /= r; sin /= r
        if (abs(atan2(sin, cos)) > 0.5) return null            // > ~28 deg between frames: not a camera pan
        val cx = w / 2.0; val cy = h / 2.0
        var tx = 0.0; var ty = 0.0
        for (k in intArrayOf(i, j)) {                          // translation = mean residual over the two pairs
            val px = corr[k * 4]; val py = corr[k * 4 + 1]
            tx += corr[k * 4 + 2] - (cos * s * (px - cx) - sin * s * (py - cy) + cx)
            ty += corr[k * 4 + 3] - (sin * s * (px - cx) + cos * s * (py - cy) + cy)
        }
        tx /= 2.0; ty /= 2.0
        if (abs(tx) > 0.6 * w || abs(ty) > 0.6 * h) return null // implausible jump
        return Sim(s, cos, sin, tx, ty)
    }

    private fun countInliers(corr: FloatArray, m: Sim, w: Int, h: Int): Int {
        val cx = w / 2.0; val cy = h / 2.0
        var n = 0
        for (k in 0 until corr.size / 4) {
            val ex = corr[k * 4 + 2] - m.mapX(corr[k * 4].toDouble(), corr[k * 4 + 1].toDouble(), cx, cy)
            val ey = corr[k * 4 + 3] - m.mapY(corr[k * 4].toDouble(), corr[k * 4 + 1].toDouble(), cx, cy)
            if (ex * ex + ey * ey <= INLIER_TOL * INLIER_TOL) n++
        }
        return n
    }

    /** Least-squares similarity refit (centroid form) over the inliers of [seed] — the model RANSAC accepted. */
    private fun refit(corr: FloatArray, seed: Sim, w: Int, h: Int): Sim? {
        val cx = w / 2.0; val cy = h / 2.0
        val ux = ArrayList<Float>(); val uy = ArrayList<Float>(); val vx = ArrayList<Float>(); val vy = ArrayList<Float>()
        for (k in 0 until corr.size / 4) {
            val px = corr[k * 4].toDouble(); val py = corr[k * 4 + 1].toDouble()
            val ex = corr[k * 4 + 2] - seed.mapX(px, py, cx, cy)
            val ey = corr[k * 4 + 3] - seed.mapY(px, py, cx, cy)
            if (ex * ex + ey * ey <= INLIER_TOL * INLIER_TOL) {
                ux += corr[k * 4]; uy += corr[k * 4 + 1]; vx += corr[k * 4 + 2]; vy += corr[k * 4 + 3]
            }
        }
        val n = ux.size
        if (n < MIN_INLIERS) return null
        var mpx = 0.0; var mpy = 0.0; var mqx = 0.0; var mqy = 0.0
        for (k in 0 until n) { mpx += ux[k]; mpy += uy[k]; mqx += vx[k]; mqy += vy[k] }
        mpx /= n; mpy /= n; mqx /= n; mqy /= n
        var den = 0.0; var a = 0.0; var b = 0.0
        for (k in 0 until n) {
            val dx0 = ux[k] - mpx; val dy0 = uy[k] - mpy
            val dx1 = vx[k] - mqx; val dy1 = vy[k] - mqy
            den += dx0 * dx0 + dy0 * dy0; a += dx0 * dx1 + dy0 * dy1; b += dx0 * dy1 - dy0 * dx1
        }
        if (den < 1e-6) return null
        a /= den; b /= den
        val s = hypot(a, b)
        if (s < 0.75 || s > 1.3) return null
        val cos = a / s; val sin = b / s
        // q = s*R*(p - mean_p) + mean_q, rewritten about the frame centre: t = mean_q - (s*R*(mean_p - c) + c)
        val tx = mqx - (cos * s * (mpx - cx) - sin * s * (mpy - cy) + cx)
        val ty = mqy - (sin * s * (mpx - cx) + cos * s * (mpy - cy) + cy)
        if (abs(tx) > 0.6 * w || abs(ty) > 0.6 * h) return null
        return Sim(s, cos, sin, tx, ty)
    }
}
