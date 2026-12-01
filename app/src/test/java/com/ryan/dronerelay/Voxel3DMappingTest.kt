package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

class Voxel3DMappingTest {

    @Test
    fun metricDepthCalibratorRecoversGroundScale() {
        val w = 448; val h = 252
        val agl = 2.0
        val gimbalDeg = -15.0
        val fx = w / 2.0 / tan(Math.toRadians(72.0) / 2.0)
        val cx = w / 2.0; val cy = h / 2.0
        val th = Math.toRadians(gimbalDeg)
        val cosT = cos(th); val sinT = sin(th)

        // Synthetic relative disparity: rel = 10 / trueDist (affine scale a = 0.1, b = 0)
        val rel = FloatArray(w * h)
        for (v in 0 until h) {
            for (u in 0 until w) {
                val bF = cosT + ((v - cy) / fx) * sinT
                val bR = (u - cx) / fx
                val bD = -sinT + ((v - cy) / fx) * cosT
                val nrm = sqrt(bF * bF + bR * bR + bD * bD)
                val downUnit = bD / nrm
                val trueD = if (downUnit > 0.15) (agl / downUnit).coerceIn(1.0, 10.0) else 10.0
                rel[v * w + u] = (10.0 / trueD).toFloat()
            }
        }
        val cal = MetricDepthCalibrator()
        val metric = cal.toMetric(rel, w, h, lo = 1.0f, hi = 8.0f, gimbalPitchDeg = gimbalDeg, aglM = agl)
        assertTrue("calibrator should lock onto ground plane", cal.lastCalibrated)
        // Check a point at true distance ~3.3 m (rel = 3.0)
        val expected = 1f / (cal.scaleA * 3.0f + cal.shiftB)
        assertTrue("recovered metric distance should be near 3.33 m, got $expected", expected in 2.8f..3.9f)
        assertTrue(metric.all { it.isFinite() })
    }

    @Test
    fun rollingVoxelMapRequiresMultiHitAndCarvesGhostsAndKeepsBehindMemory() {
        val vox = RollingVoxelMap()
        // Single noisy hit at (3.0 m north, 0 E, 2.0 m up) -> NOT confirmed yet (L_OCC=3 < OCC_THR=4)
        vox.integrateRays(0f, 0f, 2f, listOf(OccPoint(3.0f, 0f, 2.0f, 1L)))
        assertEquals("single noisy hit must not confirm obstacle", 0, vox.occupiedCount)

        // Second consistent hit confirms obstacle!
        vox.integrateRays(0f, 0f, 2f, listOf(OccPoint(3.0f, 0f, 2.0f, 2L)))
        assertTrue("two hits must confirm obstacle", vox.occupiedCount >= 1)
        assertTrue("rayClear should see wall near 3 m", vox.rayClearAtZ(0f, 0f, 0.0, 2.0f) < 3.4)

        // Move 2 m north and confirm obstacle BEHIND the drone (at -3 m south) is preserved when we stamp behind
        vox.integrateRays(0f, 0f, 2f, listOf(OccPoint(-2.5f, 0f, 2.0f, 3L), OccPoint(-2.5f, 0f, 2.0f, 4L)))
        vox.recenter(2.0f, 0f, 2.0f)   // drone moved 2 m north; rear wall is now 4.5 m behind
        val rearClear = vox.rayClearAtZ(2.0f, 0f, Math.PI, 2.0f)
        assertTrue("behind-drone wall must stay remembered after moving forward, got $rearClear", rearClear < 5.0)

        // Free-space ray-carving: rays passing THROUGH 3.0 m to a wall at 6.0 m carve the 3.0 m ghost back to free!
        repeat(6) { k ->
            vox.integrateRays(0f, 0f, 2f, listOf(OccPoint(6.0f, 0f, 2.0f, 10L + k)))
        }
        assertTrue("ray-carving must erase the cleared 3 m ghost", vox.rayClearAtZ(0f, 0f, 0.0, 2.0f) > 5.0)
    }

    @Test
    fun localDetourPlannerDucksUnderOverheadLimbAndCurvesAroundTrunk() {
        val vox = RollingVoxelMap()
        // Overhead tree limb at 1.4 m north, z = 2.2 m (blocks z=2.1 m, clear at z=1.55 m!)
        repeat(3) { k ->
            vox.integrateRays(0f, 0f, 2.1f, listOf(OccPoint(1.4f, 0f, 2.2f, k.toLong())))
        }
        val planner = LocalDetourPlanner()
        val d1 = planner.assist(VelCmd(0.02f, 0f, 0f, 0f), vox, 0f, 0f, 0.0, 2.1f, rangeM = 7.0f, seen = true)
        assertNotNull("should trigger duck-under when limb blocks at 2.1 m and 1.55 m is clear", d1)
        assertEquals("duck-under", planner.lastAction)
        assertTrue("duck-under must command positive down (descend)", d1!!.cmd.down > 0f)

        // Full-height trunk at 1.4 m north (blocks both 2.1 m and 1.55 m and 2.65 m), clear to the right
        val vox2 = RollingVoxelMap()
        repeat(3) { k ->
            vox2.integrateRays(0f, 0f, 2.1f, listOf(
                OccPoint(1.4f, 0f, 1.5f, k.toLong()),
                OccPoint(1.4f, 0f, 2.1f, k.toLong()),
                OccPoint(1.4f, 0f, 2.7f, k.toLong()),
                // Also block left side so right is clearly better
                OccPoint(1.2f, -1.0f, 2.1f, k.toLong()),
                OccPoint(0.6f, -1.2f, 2.1f, k.toLong()),
            ))
        }
        val planner2 = LocalDetourPlanner()
        val d2 = planner2.assist(VelCmd(0.02f, 0f, 0f, 0f), vox2, 0f, 0f, 0.0, 2.1f, rangeM = 7.0f, seen = true)
        assertNotNull("should curve right around full-height trunk", d2)
        assertEquals("curve-right", planner2.lastAction)
        assertTrue("curve-right must command positive right velocity", d2!!.cmd.right > 0.2f)
    }
}
