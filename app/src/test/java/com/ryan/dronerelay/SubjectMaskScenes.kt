package com.ryan.dronerelay

import kotlin.math.atan
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * ENV-2-R2 test scenes: synthetic 448x252 METRIC depth grids fed through the REAL DepthCloudMath ->
 * OccMap stages (production constants throughout: HFOV 72, stride 16, near 0.3 m, far 6 m, TTL 30 s,
 * capacity 4000). DepthCloudMapper.onDepthFlat's own gate is exercised by SubjectMaskStalenessGateTest;
 * the run harness here applies the SAME gate + the identical mask/backproject/addCloud order on a
 * pre-computed metric grid (skipping only the remapMetric stage, which K18DepthCloudTest pins separately).
 *
 * WORLD FRAME (matches DepthCloudMath output): north N=(x,0), east E=(0,y), up z; the drone sits at the
 * ORIGIN at ALT with gimbal LEVEL (0 deg) heading NORTH, so the follow bearing is 0.0 rad everywhere.
 * The scene is a flat ground plane at up=0 (at ALT=2.5 every ground ray exceeds the 6 m far cap, so the
 * ONLY point sources are the person and the cylinders), a vertical person slab 0.5 m wide / 1.8 m tall
 * whose own pixels carry the DRIFTED metric depth r_true - 1.0 (the ENV-2 root cause), and optional
 * vertical cylinders standing in for trunks / real obstacles.
 */
object SubjectMaskScenes {
    const val W = 448
    const val H = 252
    const val ALT = 2.5                       // ground at up=0; nearest ground ray 6.9 m > FAR_M -> no ground points
    const val GIMBAL_DEG = 0.0
    const val YAW_RAD = 0.0
    const val DRIFT = 1.0                     // scale drift pulls the subject ~1 m toward the drone
    const val PERSON_W = 0.5
    const val PERSON_H = 1.8
    const val TSS_FRESH = 0.1

    /** The pinhole DepthCloudMath.backproject uses (w/2/tan(HFOV/2), centre principal point, square px). */
    val FX: Double = W / 2.0 / tan(Math.toRadians(72.0) / 2.0)   // 72.0 == backproject's hfovDeg default
    val CX: Double = W / 2.0
    val CY: Double = H / 2.0

    /** Vertical cylinder: axis at (northM, eastM), radius radiusM, standing up [upLoM, upHiM]. */
    class Cylinder(val northM: Double, val eastM: Double, val radiusM: Double, val upLoM: Double, val upHiM: Double)

    private fun rayAzV(u: Int, v: Int): Pair<Double, Double> =                 // azimuth from north, elevation BELOW horizon
        atan((u - CX) / FX) to atan((v - CY) / FX)

    /** Metric depth grid: person at true range rTrue (own pixel depth rTrue - DRIFT) + cylinders + ground. */
    fun depthGrid(rTrue: Double, extra: List<Cylinder> = emptyList()): FloatArray {
        val dPerson = rTrue - DRIFT
        val out = FloatArray(W * H)
        for (v in 0 until H) {
            for (u in 0 until W) {
                val (az, el) = rayAzV(u, v)
                var best = 20.0                                               // beyond-far sentinel (backproject skips)
                val dN = cos(el) * cos(az); val dE = cos(el) * sin(az)        // horizontal unit components
                if (dN > 1e-9) {                                              // person slab front face at N = rTrue - w/2
                    val t = (rTrue - PERSON_W / 2.0) / dN
                    val up = ALT - t * tan(el)
                    if (t > 0 && kotlin.math.abs(t * dE) <= PERSON_W / 2.0 && up in 0.0..PERSON_H) best = minOf(best, dPerson)
                }
                for (c in extra) {
                    val hh = cylHit(c, dN, dE)
                    if (hh != null) {
                        val up = ALT - hh * tan(el)
                        if (up in c.upLoM..c.upHiM) best = minOf(best, hh / cos(el))
                    }
                }
                if (el > 1e-4) {                                              // flat ground at up=0
                    val t = ALT / tan(el)
                    if (t > 0 && t / cos(el) < best) best = minOf(best, t / cos(el))
                }
                out[v * W + u] = best.toFloat()
            }
        }
        return out
    }

    /** Near-hit HORIZONTAL distance of a horizontal ray (dN, dE — NOT unit: magnitude cos(elev)) with the cylinder circle. */
    private fun cylHit(c: Cylinder, dN: Double, dE: Double): Double? {
        val a = dN * dN + dE * dE
        val proj = c.northM * dN + c.eastM * dE
        val cc = c.northM * c.northM + c.eastM * c.eastM - c.radiusM * c.radiusM
        val disc = proj * proj - a * cc
        if (disc < 0) return null
        val t = (proj - sqrt(disc)) / a                          // ray parameter: horizontal pos = t * (dN, dE)
        return if (t > 0) t * kotlin.math.sqrt(a) else null      // convert to true horizontal metres
    }

    /** Independent grid truth: at least one SAMPLED grid pixel (stride 16, lower 2/3) actually hits cylinder c. */
    fun cylVisibleOnGrid(c: Cylinder): Boolean {
        var v = H / 3
        while (v < H) {
            var u = 0
            while (u < W) {
                val (az, el) = rayAzV(u, v)
                val hh = cylHit(c, cos(el) * cos(az), cos(el) * sin(az))
                if (hh != null) {
                    val up = ALT - hh * tan(el)
                    if (up in c.upLoM..c.upHiM && hh / cos(el) <= DepthCloudMath.FAR_M) return true
                }
                u += 16
            }
            v += 16
        }
        return false
    }

    /** Result of one N-frame run at 4 Hz through the production backproject + OccMap stages. */
    class Run(val occ: OccMap, val points: MutableList<OccPoint>, val maskedPerFrame: List<Int>, val rayClearPerFrame: List<Double>)

    /**
     * Run nFrames at 4 Hz: metric grid -> [SubjectMask] gate identical to DepthCloudMapper.onDepthFlat
     * (applied only when mask=true and the estimate is fresh) -> backproject -> OccMap.addCloud.
     * estRangeFn(trueRange) is the TRACKER estimate (true range with the same 1 m drift the pixels carry).
     */
    fun run(nFrames: Int = 60, mask: Boolean, rStart: Double = 2.5, rStep: Double = 0.1,
            extra: List<Cylinder> = emptyList(), tssS: Double = TSS_FRESH,
            estRangeFn: (Double) -> Double = { it - DRIFT }): Run {
        val occ = OccMap()                                                    // production TTL 30 s, capacity 4000
        val points = ArrayList<OccPoint>()
        val masked = ArrayList<Int>(); val rcs = ArrayList<Double>()
        for (frame in 0 until nFrames) {
            val rTrue = rStart + rStep * frame
            val est = SubjectEst(0.0, estRangeFn(rTrue), tssS)
            val metric = depthGrid(rTrue, extra)
            masked += if (mask && est.tssSec <= SubjectMask.MAX_TSS_SEC &&
                est.rangeM.isFinite() && est.rangeM >= SubjectMask.R_MIN_M
            ) SubjectMask.apply(metric, W, H, YAW_RAD, GIMBAL_DEG, ALT, est) else 0
            val pts = DepthCloudMath.backproject(metric, W, H, GIMBAL_DEG.toFloat(), YAW_RAD, ALT, 1000L + frame * 250L)
            points += pts
            occ.addCloud(pts)
            rcs += occ.rayClear(0f, 0f, YAW_RAD)
        }
        check(occ.pointCount == points.size) { "OccMap evicted/expired fixtures: ${occ.pointCount} vs ${points.size}" }
        return Run(occ, points, masked, rcs)
    }

    /** Shortest 3D distance from a point to the person's vertical track: north in nLo..nHi, east 0, up 0..PERSON_H. */
    fun distToTrack(p: OccPoint, nLo: Double, nHi: Double): Double {
        val nn = p.northM.toDouble().coerceIn(nLo, nHi)
        val up = p.upM.toDouble()
        val vertical = when {
            up < 0.0 -> -up
            up > PERSON_H -> up - PERSON_H
            else -> 0.0
        }
        return hypot(hypot(p.northM.toDouble() - nn, p.eastM.toDouble()), vertical)
    }
}
