package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * K-18 depth -> OccMap geometry: the card's golden case is a WALL 2 m ahead at gimbal -10 deg, heading
 * north, altM 2.1 — points must land ~2 m north and BELOW the camera; the pitch sign (nose-down => rays
 * DOWN) is exactly what this pins down. Expected numbers computed independently in python from the same
 * frozen pinhole + Ry(pitch) formulas (fx from the app 72 deg HFOV, stride 16, lower 2/3 rows).
 */
class K18DepthCloudTest {

    private val W = 448
    private val H = 252
    private fun uniform(depth: Float) = FloatArray(W * H) { depth }
    private fun med(xs: List<Float>): Float = xs.sorted().let { it[it.size / 2] }

    @Test
    fun wallTwoMetresAheadGimbalMinus10() {
        val pts = DepthCloudMath.backproject(uniform(2.0f), W, H, gimbalPitchDeg = -10f, headingDeg = 0.0, altM = 2.1, tMs = 1L)
        assertEquals(308, pts.size)
        for (p in pts) {
            assertTrue("north ${p.northM}", p.northM > 1.35f && p.northM < 2.05f)
            assertTrue("east ${p.eastM}", abs(p.eastM) < 1.2f)          // +-36 deg hfov at ~2 m
            assertTrue("up ${p.upM}", p.upM > 1.0f && p.upM < 2.1f)     // strictly BELOW the camera height
        }
        val centre = pts.filter { abs(it.eastM) < 0.05f }               // the u-centre column rays
        assertEquals(11, centre.size)
        assertEquals(1.9123, med(centre.map { it.northM }).toDouble(), 0.02)
        assertEquals(1.5144, med(centre.map { it.upM }).toDouble(), 0.02)
        // THE sign guard: nose-down camera at altitude sees the wall BELOW the camera -> up < altM everywhere
        assertTrue("up median must be below altM (nose-down)", med(centre.map { it.upM }) < 2.1f)
        // python: the centre point nearest up=1.753 sits at (1.9625 N, 0 E, 1.7144 up)
        val mid = centre.minByOrNull { abs(it.upM - 1.753f) }!!
        assertEquals(1.7144, mid.upM.toDouble(), 0.02)
        assertEquals(1.9625, mid.northM.toDouble(), 0.02)
    }

    @Test
    fun headingEastRotatesToEast() {
        val pts = DepthCloudMath.backproject(uniform(2.0f), W, H, 0f, 90.0, 2.0, 1L)
        val centre = pts.filter { abs(it.northM) < 0.05f }
        assertEquals(11, centre.size)
        assertEquals(1.9817, med(centre.map { it.eastM }).toDouble(), 0.02)   // due east, level camera
    }

    @Test
    fun levelCameraGimbal0FanAroundCameraHeight() {
        // gimbal level: the lower-2/3 row fan spans ~-7..+20 deg below horizon-ish -> up = altM + [-1.1, +0.4]
        val pts = DepthCloudMath.backproject(uniform(3.0f), W, H, 0f, 0.0, 4.0, 1L)
        for (p in pts) assertTrue("up ${p.upM}", p.upM in 2.90f..4.41f)
        assertEquals(3.633, med(pts.filter { abs(it.eastM) < 0.05f }.map { it.upM }).toDouble(), 0.05)
    }

    @Test
    fun depthBoundsSkip() {
        assertEquals(0, DepthCloudMath.backproject(uniform(0.2f), W, H, 0f, 0.0, 2.0, 1L).size)     // < 0.3 m skipped
        assertEquals(0, DepthCloudMath.backproject(uniform(6.5f), W, H, 0f, 0.0, 2.0, 1L).size)     // > 6 m skipped
        assertTrue(DepthCloudMath.backproject(uniform(0.3f), W, H, 0f, 0.0, 2.0, 1L).isNotEmpty())  // boundary inclusive
        assertTrue(DepthCloudMath.backproject(uniform(6.0f), W, H, 0f, 0.0, 2.0, 1L).isNotEmpty())
        val withNaN = uniform(1.0f)
        withNaN[84 * W + 0] = Float.NaN          // two SAMPLED grid positions (first grid row v=84)
        withNaN[84 * W + 16] = Float.NEGATIVE_INFINITY
        val pts = DepthCloudMath.backproject(withNaN, W, H, 0f, 0.0, 2.0, 1L)
        assertEquals(306, pts.size)                                                                  // two samples skipped, rest kept
    }

    @Test
    fun remapMetricIsMonotoneDisparityToDistance() {
        // larger relative disparity = closer: lo -> far, hi -> near, midpoint linear
        val out = DepthCloudMath.remapMetric(floatArrayOf(0f, 0.5f, 1f), lo = 0f, hi = 1f, nearM = 0.3f, farM = 6f)
        assertEquals(6.0f, out[0], 1e-6f)
        assertEquals(3.15f, out[1], 1e-6f)
        assertEquals(0.3f, out[2], 1e-6f)
        val flat = DepthCloudMath.remapMetric(floatArrayOf(0.7f, 0.7f), 0.7f, 0.7f)                  // degenerate span: no crash
        assertTrue(flat.all { it.isFinite() })
    }

    @Test
    fun mapperFeedsOccMapHomeRelative() {
        val occ = OccMap()
        val mapper = DepthCloudMapper(occ,
            posReference = { Pair(10f, 5f) },                                  // drone hovering 10 N / 5 E of home
            tReference = { Triple(-10.0, 0.0, 2.1) },                          // gimbal -10, heading north, alt 2.1
            enabled = { true })
        // relative disparity 0.701754 in [0,1] remaps linearly (far 6 -> near 0.3) to exactly 2.0 m
        mapper.onDepthFlat(uniform(0.701754f), W, H, lo = 0f, hi = 1f, tMs = 123L)
        assertEquals(308, occ.pointCount)
        // home-relative: the wall sits ~2 m north of the DRONE at (10, 5): python rayclear = 1.7154
        assertEquals(1.7154, occ.rayClear(10f, 5f, 0.0), 0.03)
        assertEquals("from home the beam misses the offset cloud", 8.0, occ.rayClear(0f, 0f, 0.0), 0.0)
        // disabled mapper must not write
        val occ2 = OccMap()
        DepthCloudMapper(occ2, posReference = { Pair(0f, 0f) }, tReference = { Triple(0.0, 0.0, 2.0) }, enabled = { false })
            .onDepthFlat(uniform(2.0f), W, H, lo = 0f, hi = 1f, tMs = 1L)
        assertEquals(0, occ2.pointCount)
    }
}
