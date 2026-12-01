package com.ryan.dronerelay

import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

/**
 * Depth -> OccMap feed (card K-18 item 9). The math object is PURE and JVM-unit-tested; the class is the
 * Android-side glue called from the depth thread when a metric-remapped depth map is available.
 *
 * SIGN DERIVATION (documented per card). Camera pinhole ray, x-right / y-down / z-forward:
 *   d_cam = ((u-cx)/fx, (v-cy)/fy, 1)
 * Body frame (x=fwd, y=right, z=DOWN) via the frozen cam_to_body base of follow_pilot.py L138 (rows
 * [z_cam, x_cam, y_cam]), then the pitch rotation Ry(theta) about body y with theta = gimbal pitch
 * (negative = nose down, follow_pilot.py L140):
 *   d_body = (dz*cos + dy*sin,  dx,  -dz*sin + dy*cos)     (dx/dy/dz = d_cam components)
 * so a nose-down pitch (-10 deg) on the centre pixel gives d_body_down = -sin(-10) = +0.17 > 0: rays tilt
 * DOWN with nose-down pitch, exactly the convention in the header ("nose-down pitch means points rotate
 * DOWN"). World: Geo.bodyToNe turns body (fwd,right) into (N,E); the body down axis is world -up, so a
 * point at ray-distance L lands at up = altM - L*d_body_down. Frame: home-relative N/E, up = metres above
 * the ground under the engage point when altM is the terrain alt (with flat ground that is z_agl).
 *
 * METRIC SCALE HONESTY: DepthEstimator is Depth-Anything V2 — RELATIVE disparity, larger = closer. The
 * glue remaps it linearly to metres with an EMA-normalised span ([NEAR_M, FAR_M]). This is an APPROXIMATION
 * (recorded as a deviation on card K-18): wrong scale biases the shield early/late but never fabricates
 * clearance — unseen space stays unknown and the OccMap keep-out (0.764) still applies to what WAS seen.
 */
object DepthCloudMath {
    const val NEAR_M = 0.3f          // card: skip depth < 0.3 m
    const val FAR_M = 6.0f           // card: skip depth > 6 m

    /**
     * Back-project a metric depth map (metres along the ray; NaN/Inf/out-of-band samples skipped) into
     * home-frame points. stride/rowStart as per card: stride-16 px grid over the LOWER 2/3 of rows
     * (sky/horizon rows carry no flying-band obstacles). fx from the app HFOV (72 deg, the CameraMotion
     * constant), fy = fx (square pixels; vertical FOV follows from 16:9), principal point at the centre.
     */
    fun backproject(
        depth: FloatArray, w: Int, h: Int,
        gimbalPitchDeg: Float, headingDeg: Double, altM: Double, tMs: Long,
        stride: Int = 16, hfovDeg: Double = 72.0,
        nearM: Float = NEAR_M, farM: Float = FAR_M,
    ): List<OccPoint> {
        val fx = w / 2.0 / tan(Math.toRadians(hfovDeg) / 2.0)
        val fy = fx
        val cx = w / 2.0; val cy = h / 2.0
        val th = Math.toRadians(gimbalPitchDeg.toDouble())
        val cosT = cos(th); val sinT = sin(th)
        val out = ArrayList<OccPoint>()
        val row0 = h / 3                                    // lower 2/3 of the rows
        var v = row0
        while (v < h) {
            var u = 0
            while (u < w) {
                val d = depth[v * w + u]
                if (d.isFinite() && d >= nearM && d <= farM) {
                    // ray direction in body frame (see header sign derivation)
                    val bF = cosT + ((v - cy) / fy) * sinT
                    val bR = (u - cx) / fx
                    val bD = -sinT + ((v - cy) / fy) * cosT
                    val nrm = kotlin.math.sqrt(bF * bF + bR * bR + bD * bD)
                    val (dN, dE) = Geo.bodyToNe((bF / nrm).toFloat(), (bR / nrm).toFloat(), headingDeg.toFloat())
                    out += OccPoint(
                        dN * d, dE * d,
                        (altM - d * (bD / nrm)).toFloat(), tMs,
                    )
                }
                u += stride
            }
            v += stride
        }
        return out
    }

    /** Same points, translated to the drone's current home-relative position (OccMap is HOME-anchored). */
    fun offset(pts: List<OccPoint>, posN: Float, posE: Float): List<OccPoint> =
        pts.map { OccPoint(it.northM + posN, it.eastM + posE, it.upM, it.tMs) }

    /**
     * Relative-disparity -> metres remap: rel is larger for CLOSER pixels, so distance falls linearly from
     * farM at the frame's minimum disparity to nearM at the maximum (EMA lo/hi from ObstacleGrid.Norm style).
     */
    fun remapMetric(rel: FloatArray, lo: Float, hi: Float, nearM: Float = NEAR_M, farM: Float = FAR_M): FloatArray {
        // K18-REV-C: degenerate span (lo >= hi, or lo/hi NaN from an upstream EMA bug) would clamp to 1e-3 and
        // saturate every pixel to near-binary garbage depth. Conservative all-clear: report everything far.
        if (!(hi > lo)) return FloatArray(rel.size) { farM }
        val span = hi - lo
        return FloatArray(rel.size) { i ->
            val t = ((rel[i] - lo) / span).coerceIn(0f, 1f)
            farM - t * (farM - nearM)
        }
    }
}

/**
 * Glue: owns the OccMap, converts each fresh relative depth grid (448x252, produced by DepthEstimator on
 * its own thread) with [DepthCloudMath] and pushes confirmed points. Runs entirely on the depth thread;
 * OccMap itself is synchronized for the pilot-thread readers.
 */
class DepthCloudMapper(
    val occ: OccMap,
    private val tReference: () -> Triple<Double, Double, Double>,  // (gimbalPitchDeg, headingDeg, altM) from telemetry
    private val posReference: () -> Pair<Float, Float>,            // (northM, eastM) home-relative (0,0 until home known)
    private val enabled: () -> Boolean = { true },
    // ENV-2-R2: the tracker's subject estimate feeding [SubjectMask] (null = no fresh estimate -> no-op).
    private val subjectRef: () -> SubjectEst? = { null },
    private val maskEnabled: () -> Boolean = { true },
    // Outdoor live-flight depth hygiene: DepthAnything V2 is relative disparity, so linear [0.3, 6]
    // maps open-yard lawn/foreground to 0.3 m right at the nose (maxP=1.0 -> vx=0). When true and
    // airborne (alt >= 1.2 m), blank the bottom 1/3 ground strip and remap onto [1.8 m, 8.0 m] so
    // open yard reads clear while closer real obstacles still populate OccMap & StopShield.
    private val outdoorScale: Boolean = false,
    private val voxels: RollingVoxelMap? = null,
    private val calibrator: MetricDepthCalibrator? = null,
    private val aglReference: (() -> Double)? = null,
    private val onVoxelSnapshot: ((Long, Float, Float, Float, Float, FloatArray) -> Unit)? = null,
) {
    /** Masked-pixel count of the last [onDepthFlat] (0 when masked off / no fresh estimate). Readable for diagnostics; the cadence log line is deliberately unchanged. */
    @Volatile var lastMaskedPx = 0; private set

    fun onDepthFlat(flat: FloatArray, w: Int, h: Int, lo: Float, hi: Float, tMs: Long) {
        if (!enabled()) return
        val (gimbalDeg, headingDeg, altM) = tReference()
        val (posN, posE) = posReference()
        val aglM = aglReference?.invoke()?.takeIf { it.isFinite() && it > 0.2 } ?: altM
        val liveOutdoor = outdoorScale && aglM >= 1.2
        val nearM = if (calibrator != null) MetricDepthCalibrator.MIN_M else if (liveOutdoor) 1.8f else DepthCloudMath.NEAR_M
        val farM = if (calibrator != null) MetricDepthCalibrator.MAX_M else if (liveOutdoor) 8.0f else DepthCloudMath.FAR_M
        val metric = if (calibrator != null) {
            calibrator.toMetric(flat, w, h, lo, hi, gimbalDeg, aglM)
        } else {
            DepthCloudMath.remapMetric(flat, lo, hi, nearM = nearM, farM = farM)
        }
        if (liveOutdoor && calibrator == null) {
            // Blank bottom 1/3 ground strip when using uncalibrated linear remap
            val groundRow = (h * 2) / 3
            if (groundRow < h && groundRow * w < metric.size) {
                java.util.Arrays.fill(metric, groundRow * w, metric.size, 0f)
            }
        }
        // ENV-2-R2 subject mask: AFTER metric remap, BEFORE backproject (zeroed pixels are skipped by
        // backproject's d.isFinite && d >= nearM filter). Freshness gate: tss <= 0.5 s — no fresh tracker
        // estimate means NO masking (a real obstacle must never be blanked on a stale guess).
        lastMaskedPx = if (maskEnabled()) {
            val est = subjectRef()
            if (est != null && est.tssSec.isFinite() && est.tssSec <= SubjectMask.MAX_TSS_SEC &&
                est.rangeM.isFinite() && est.rangeM >= SubjectMask.R_MIN_M
            ) SubjectMask.apply(metric, w, h, Math.toRadians(headingDeg), gimbalDeg, aglM, est) else 0
        } else 0
        val pts = DepthCloudMath.backproject(metric, w, h, gimbalDeg.toFloat(), headingDeg, aglM, tMs, nearM = nearM, farM = farM)
        // Reject ground/lawn points (upM < 0.75 m) and high canopy above the drone
        val zLo = if (aglM >= 1.2) 0.75 else -0.5
        val zHi = aglM + 1.5
        val worldPts = DepthCloudMath.offset(pts.filter { it.upM >= zLo && it.upM <= zHi }, posN, posE)
        occ.addCloud(worldPts)
        if (voxels != null) {
            voxels.integrateRays(posN, posE, aglM.toFloat(), worldPts)
            onVoxelSnapshot?.let { cb ->
                val snap = voxels.snapshotOccupied(600)
                if (snap.isNotEmpty()) cb(tMs, posN, posE, aglM.toFloat(), headingDeg.toFloat(), snap)
            }
        }
    }
}
