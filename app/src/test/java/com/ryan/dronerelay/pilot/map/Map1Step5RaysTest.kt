package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test
import kotlin.math.sqrt

/**
 * Step 5 (docs/MAP1_GUIDE.md, convention in M5_DESIGN §4): depth pixels -> world rays.
 * Hand cases: yaw 0 centre = north, yaw 90 = east, pitch -90 = straight down; plus count,
 * unit-normalisation, corner fan-out and the subsample column mapping (clamped at w-1).
 */
class Map1Step5RaysTest {
    private val cfg = GridConfig()
    private val fx = 42.7f // parity hFOV 73.7 deg at width 64 (M5_DESIGN §4)

    private fun frame(w: Int = 64, h: Int = 36, v: Float = 5f) =
        DepthFrame(0L, w, h, fx, fx, w / 2f, h / 2f, FloatArray(w * h) { v })

    private fun pose(yaw: Float = 0f, pitch: Float = 0f) = GridPose(0L, 0f, 0f, -1.5f, yaw, pitch)

    private fun dirAt(dirs: FloatArray, rayIdx: Int) = Triple(dirs[3 * rayIdx], dirs[3 * rayIdx + 1], dirs[3 * rayIdx + 2])

    @Test fun centreRayPointsWhereTheCameraLooks() {
        val raysCfg = cfg.copy(raysX = 63, raysY = 35)
        val centre = (35 / 2) * 63 + 31 // row 17, col 31 of the ray grid -> sampled pixel (row 18, col 32)
        val (x, y, z) = dirAt(CameraRays.directions(pose(), frame(), raysCfg), centre)
        assertEquals("yaw 0 / pitch 0 -> north", 1.0, x.toDouble(), 0.02); assertEquals(0.0, y.toDouble(), 0.02); assertEquals(0.0, z.toDouble(), 0.02)
        val (x90, y90, z90) = dirAt(CameraRays.directions(pose(yaw = 90f), frame(), raysCfg), centre)
        assertEquals("yaw 90 -> east", 0.0, x90.toDouble(), 0.02); assertEquals(1.0, y90.toDouble(), 0.02); assertEquals(0.0, z90.toDouble(), 0.02)
        val (xd, yd, zd) = dirAt(CameraRays.directions(pose(pitch = -90f), frame(), raysCfg), centre)
        assertEquals("pitch -90 -> straight down", 0.0, xd.toDouble(), 0.05); assertEquals(0.0, yd.toDouble(), 0.05); assertEquals(1.0, zd.toDouble(), 0.05)
    }

    @Test fun everyRayIsUnitLengthAndCountIsExact() {
        val dirs = CameraRays.directions(pose(), frame(), cfg)
        assertEquals(3 * 64 * 36, dirs.size)
        var i = 0
        while (i < dirs.size) {
            val (a, b, c) = dirAt(dirs, i / 3)
            assertEquals("ray ${i / 3} must be unit length", 1.0, sqrt(a * a + b * b + c * c).toDouble(), 1e-3)
            i += 3
        }
    }

    @Test fun cornerPixelsFanOutward() {
        val dirs = CameraRays.directions(pose(), frame(), cfg)
        val (n0, e0, d0) = dirAt(dirs, 0) // top-left pixel (row 0, col 0)
        val (_, ec, dc) = dirAt(dirs, 18 * 64 + 32) // centre column reference
        assertTrue("top-left ray leans west of centre col", e0 < ec)
        assertTrue("top-left ray looks up above centre row", d0 < dc)
        assertTrue("bottom-row centre ray looks below centre row", dirAt(dirs, 35 * 64 + 32).third > dc)
        assertTrue("n-component unused guard", n0 > 0f) // all rays still roughly forward at 64x36 FOV
    }

    @Test fun subsamplingClampsToTheLastColumn() {
        // raysX 64 on a 32 px wide frame: ray cols 62 and 63 both clamp to pixel col 31.
        val dirs = CameraRays.directions(pose(), frame(w = 32, h = 18), cfg)
        val last = dirAt(dirs, 18 * 64 + 63)
        val prev = dirAt(dirs, 18 * 64 + 62)
        val prev2 = dirAt(dirs, 18 * 64 + 61)
        assertEquals(last.first.toDouble(), prev.first.toDouble(), 0.0); assertEquals(last.second.toDouble(), prev.second.toDouble(), 0.0); assertEquals(last.third.toDouble(), prev.third.toDouble(), 0.0)
        assertTrue("ray 61 must sample an earlier pixel column", last.second != prev2.second)
    }

    @Test fun halfResolutionRaysSampleEveryOtherColumn() {
        val dirs = CameraRays.directions(pose(), frame(), cfg.copy(raysX = 32))
        val r31 = dirAt(dirs, 18 * 32 + 31) // col floor(31.5 * 2) = 63 (clamped to w-1)
        val r30 = dirAt(dirs, 18 * 32 + 30) // col 61
        assertTrue("last ray samples the clamped final column and must differ from ray 30", r31.second != r30.second)
    }
}
