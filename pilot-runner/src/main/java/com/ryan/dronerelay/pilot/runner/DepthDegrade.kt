package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.plan3d.Box
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.random.Random

/**
 * DEGRADE-1: the MEASURED phone depth-error curve (MS-5 two-segment "D1 curve") injected into
 * the sim's TRUE depth, per seed, deterministically. The error model is a byte-exact port of
 * planner2.py class CurveSensor + BAND_X/BAND_BIAS/BAND_SIG (imit2 teacher, DESIGN.md D1) — the
 * numbers are MEASUREMENTS, do not "fix" them here.
 *
 * Model (error level k scales the WHOLE measured error):
 *   anchors    x = [0.5, 1.5, 3.5, 6.5] m, linear between, CLAMPED outside (np.interp port);
 *   per frame  e = 0.6*e + sqrt(1-0.36) * N(0, mean_sigma)   (mean_sigma = mean over the
 *              frame's valid pixels of sig(d_true); AR(1) shared across the frame, like the
 *              twin's CurveSensor);
 *   per pixel  d' = d * exp(k*bias(d) + k*e + N(0, k*sig_pix)) with d = TRUE distance and the
 *              band lookup on the TRUE per-pixel distance BEFORE perturbing.
 *
 * Extras (Claude Code directive 2026-11-16 + blank-surface rule from the same lineage):
 *  - THIN structures (GT box whose two HORIZONTAL dims are both < 0.25 m): pixels whose camera
 *    ray hits a thin box get sigma_eff = 2*sig and dropout prob 0.30*k (prob clipped at 0.5).
 *  - BLANK surfaces (d >= 5.0 m and locally smooth: |d - d(x±4)| and |d - d(y±4)| all < 0.05 m):
 *    dropout prob 0.15*k (clipped at 0.5).
 *  A dropped pixel gets conf = 0f — RollingGrid.update skips ANY ray with conf < minConf, so the
 *  cell stays UNKNOWN: the correct dropout representation. Dropout is NEVER encoded as inf
 *  (an inf ray walks free to maxRayM — a FALSE FREE) nor as 0/negative.
 *
 * Determinism: kotlin.random.Random seeded from (routeSeed, k) via [deriveDegradeSeed]; the RNG
 * stream depends ONLY on pixel order + frame index (row-major scan, one Gaussian per valid pixel
 * for the jitter, one uniform per dropout-candidate pixel, one Gaussian per frame for the AR
 * term) — never on JVM schedule. Invalid (non-finite / <= 0) pixels pass through and consume no
 * random draws.
 *
 * k == 0 is an identity pass-through (returns the frame unchanged, no draws, no allocation); the
 * eval runner additionally never calls apply() at k == 0 (single choke point after
 * parseDepthJson), so the k=0 arm stays byte-identical to the untouched pipeline.
 */

// D1 measured band table (MS-5, planner2.py:46-48): anchors = band mid-points, clamped outside.
internal val BAND_X = floatArrayOf(0.5f, 1.5f, 3.5f, 6.5f)
internal val BAND_BIAS = floatArrayOf(0.15f, 0.06f, -0.06f, -0.10f)
internal val BAND_SIG = floatArrayOf(0.14f, 0.10f, 0.08f, 0.06f)
internal const val AR_RHO = 0.6                        // twin CurveSensor rho
internal const val AR_SIGMA_SCAL = 0.8                 // sqrt(1 - rho^2)
internal const val THIN_DIM_M = 0.25f                  // both horizontal dims < this => thin
internal const val THIN_DROP_P = 0.30f                 // dropout prob = 0.30*k ...
internal const val BLANK_MIN_D_M = 5.0f                // far ...
internal const val BLANK_SMOOTH_TOL_M = 0.05f          // locally smooth (±4 px, x and y) ...
internal const val BLANK_DROP_P = 0.15f                // => dropout prob 0.15*k
internal const val DROP_P_CAP = 0.5f                   // both dropout probs clipped at 0.5
internal const val BLANK_SMOOTH_PX = 4                 // ±4 px neighbour stride

/** np.interp port: linear between anchors [xs], CLAMPED (ys.first/ys.last) outside. */
internal fun bandInterp(x: Float, xs: FloatArray, ys: FloatArray): Float {
    if (x <= xs.first()) return ys.first()
    if (x >= xs.last()) return ys.last()
    for (i in 1 until xs.size) {
        if (x <= xs[i]) {
            val t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
        }
    }
    return ys.last()   // unreachable given the clamp above
}

internal fun bandBias(d: Float): Float = bandInterp(d, BAND_X, BAND_BIAS)
internal fun bandSigma(d: Float): Float = bandInterp(d, BAND_X, BAND_SIG)

/** Thin structure: BOTH horizontal dims (sx=north, sy=east) strictly under 0.25 m. */
internal fun isThinBox(b: Box): Boolean = b.sx < THIN_DIM_M && b.sy < THIN_DIM_M

/** RNG seed derivation — (routeSeed, k) -> Long. Same pair, same stream, any JVM run. */
internal fun deriveDegradeSeed(routeSeed: Int, k: Float): Long =
    routeSeed.toLong() * 1_000_003L + (k.toBits().toLong() and 0xFFFF_FFFFL)

/**
 * Deterministic standard normal via Box-Muller on two nextDouble draws (the Kotlin stdlib has no
 * public nextGaussian). Uses only the seeded stream -> byte-identical on any run; u==0 guarded
 * (log(0) = -inf).
 */
private fun Random.gauss(): Double {
    var u = nextDouble()
    if (u < 1e-12) u = 1e-12
    return sqrt(-2.0 * ln(u)) * cos(2.0 * Math.PI * nextDouble())
}

/**
 * Per-seed stateful depth degrader (constructed fresh per seed inside runSeed; no reset needed).
 * Feed the current camera pose via [setPose] (the runner builds it exactly like grid.update's
 * GridPose: pose + CAM_OFF_M forward) right before each [apply]. Dropped pixels accumulate in
 * [droppedPixels] for the end-of-seed print.
 */
class DepthDegrade(val k: Float, boxes: List<Box>, rngSeed: Long) {
    val thinBoxes: List<Box> = boxes.filter { isThinBox(it) }
    var droppedPixels: Long = 0L; private set
    var frameCount: Long = 0L; private set
    private val rng = Random(rngSeed)
    private var e = 0.0                       // shared AR(1) frame error (k=1 scale, scaled by k in the exponent)
    private var pose: GridPose? = null        // camera pose (already CAM_OFF_M-forward), set per frame

    fun setPose(p: GridPose) { pose = p }

    /** Degraded COPY of [frame] (same tMs/w/h/intrinsics/camPitchDeg); k==0 returns [frame] itself. */
    fun apply(frame: DepthFrame): DepthFrame {
        if (k == 0f) return frame
        frameCount++
        val w = frame.width; val h = frame.height; val n = w * h
        val src = frame.meters
        val out = FloatArray(n)

        // ---- pass 1: mean band sigma over valid pixels (TRUE distances), then the AR step ----
        var sigSum = 0.0
        var nValid = 0
        for (i in 0 until n) {
            val d = src[i]
            if (d.isFinite() && d > 0f) { sigSum += bandSigma(d); nValid++ }
        }
        val meanSig = if (nValid > 0) sigSum / nValid else 0.0
        e = AR_RHO * e + AR_SIGMA_SCAL * meanSig * rng.gauss()

        val mask = thinMask(frame)   // null when no pose or no thin boxes

        var conf = frame.conf
        var confCopied = false
        for (row in 0 until h) {
            val v = (row + 0.5f - frame.cy) / frame.fy
            for (col in 0 until w) {
                val i = row * w + col
                val d = src[i]
                if (!d.isFinite() || d <= 0f) { out[i] = d; continue }   // no-return pixel: pass through, no draws
                val bias = bandBias(d)
                var sig = bandSigma(d)
                var pDrop = 0f
                if (mask != null && mask[i]) { sig *= 2f; pDrop = THIN_DROP_P }
                if (pDrop < BLANK_DROP_P && d >= BLANK_MIN_D_M && blankSmooth(frame, row, col)) pDrop = BLANK_DROP_P
                if (pDrop > 0f) { pDrop = minOf(pDrop * k, DROP_P_CAP) }
                val exponent = (k * bias).toDouble() + k * e + (k * sig) * rng.gauss()
                var nd = d.toDouble() * exp(exponent)
                if (!nd.isFinite() || nd <= 0.0) nd = d.toDouble()   // never emit inf/<=0 from the jitter
                out[i] = nd.toFloat()
                if (pDrop > 0f && rng.nextFloat() < pDrop) {
                    if (!confCopied) { conf = frame.conf?.copyOf() ?: FloatArray(n) { 1f }; confCopied = true }
                    conf!![i] = 0f
                    droppedPixels++
                }
            }
        }
        return DepthFrame(frame.tMs, w, h, frame.fx, frame.fy, frame.cx, frame.cy, out, conf, frame.camPitchDeg)
    }

    /**
     * Per-pixel TRUE-ray -> thin-box classification (slab test from the camera origin, ray dirs
     * from the frame's OWN fx/fy/cx/cy + pose yaw + frame camPitchDeg — the CameraRays.directions
     * convention). Null when no pose is set or no thin box exists. Public for the unit tests.
     */
    fun thinMask(frame: DepthFrame): BooleanArray? {
        val p = pose ?: return null
        if (thinBoxes.isEmpty()) return null
        val w = frame.width; val h = frame.height
        // camera basis (NED): forward f, right r, camera-down dcam = f x r (CameraRays.kt)
        val psi = Math.toRadians(p.yawDeg.toDouble()); val b = Math.toRadians(frame.camPitchDeg.toDouble())
        val fx = cos(psi) * cos(b); val fy = sin(psi) * cos(b); val fz = -sin(b)
        val rx = -sin(psi); val ry = cos(psi); val rz = 0.0
        val dx = fy * rz - fz * ry; val dy = fz * rx - fx * rz; val dz = fx * ry - fy * rx
        val oN = p.north.toDouble(); val oE = p.east.toDouble(); val oD = p.down.toDouble()
        val out = BooleanArray(w * h)
        for (row in 0 until h) {
            val v = (row + 0.5f - frame.cy) / frame.fy
            for (col in 0 until w) {
                val i = row * w + col
                val u = (col + 0.5f - frame.cx) / frame.fx
                val x = u * rx + v * dx + fx; val y = u * ry + v * dy + fy; val z = u * rz + v * dz + fz
                val inv = 1.0 / sqrt(x * x + y * y + z * z)
                val xn = x * inv; val ye = y * inv; val zd = z * inv
                for (bx in thinBoxes) {
                    if (rayHitsSlab(oN, oE, oD, xn, ye, zd, bx)) { out[i] = true; break }
                }
            }
        }
        return out
    }

    /** Axis-aligned slab intersection: hit iff the entry distance is at or before the exit and the exit is forward. */
    private fun rayHitsSlab(ox: Double, oy: Double, oz: Double, dx: Double, dy: Double, dz: Double, b: Box): Boolean {
        var t0 = Double.NEGATIVE_INFINITY
        var t1 = Double.POSITIVE_INFINITY
        // N axis
        if (abs(dx) < 1e-12) { if (ox < b.nMin || ox > b.nMax) return false }
        else { val ta = (b.nMin - ox) / dx; val tb = (b.nMax - ox) / dx; t0 = maxOf(t0, minOf(ta, tb)); t1 = minOf(t1, maxOf(ta, tb)) }
        if (t1 < t0 || t1 < 0.0) return false
        // E axis
        if (abs(dy) < 1e-12) { if (oy < b.eMin || oy > b.eMax) return false }
        else { val ta = (b.eMin - oy) / dy; val tb = (b.eMax - oy) / dy; t0 = maxOf(t0, minOf(ta, tb)); t1 = minOf(t1, maxOf(ta, tb)) }
        if (t1 < t0 || t1 < 0.0) return false
        // D axis
        if (abs(dz) < 1e-12) { if (oz < b.dMin || oz > b.dMax) return false }
        else { val ta = (b.dMin - oz) / dz; val tb = (b.dMax - oz) / dz; t0 = maxOf(t0, minOf(ta, tb)); t1 = minOf(t1, maxOf(ta, tb)) }
        return t1 >= t0 && t1 >= 0.0
    }

    /** Blank smooth far surface: d >= 5 m with |d - neighbour| < 0.05 m at x±4 and y±4 (all in-bounds). */
    private fun blankSmooth(f: DepthFrame, row: Int, col: Int): Boolean {
        val s = BLANK_SMOOTH_PX
        if (col < s || col >= f.width - s || row < s || row >= f.height - s) return false
        val d = f.at(row, col)
        val dl = f.at(row, col - s); val dr = f.at(row, col + s)
        val du = f.at(row - s, col); val dd = f.at(row + s, col)
        return dl.isFinite() && dr.isFinite() && du.isFinite() && dd.isFinite() &&
            abs(dl - d) < BLANK_SMOOTH_TOL_M && abs(dr - d) < BLANK_SMOOTH_TOL_M &&
            abs(du - d) < BLANK_SMOOTH_TOL_M && abs(dd - d) < BLANK_SMOOTH_TOL_M
    }
}
