package com.ryan.dronerelay.world

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.abs

class VizColorsTest {

    private val tol = 1.0 / 255.0 + 1e-9   // ARGB quantisation tolerance

    @Test fun rampEndsAreTheDocStops() {
        val lo = VizColors.ramp(0f)
        assertEquals(0.20, lo[0], tol); assertEquals(0.30, lo[1], tol); assertEquals(0.48, lo[2], tol)
        val hi = VizColors.ramp(1f)
        assertEquals(0.80, hi[0], tol); assertEquals(0.45, hi[1], tol); assertEquals(0.33, hi[2], tol)
    }

    @Test fun everyStopReproducesItself() {
        for (i in VizColors.RAMP_H.indices) {
            val got = VizColors.ramp(VizColors.RAMP_H[i])
            val want = VizColors.RAMP_RGB[i]
            for (c in 0 until 3) assertEquals("stop $i ch $c", want[c], got[c], tol)
        }
    }

    @Test fun betweenStopsIsLinearLerp() {
        // h01 = 0.175 is the exact midpoint between stop 0 and stop 1 (0 .. 0.35)
        val mid = VizColors.ramp(0.175f)
        val a = VizColors.RAMP_RGB[0]; val b = VizColors.RAMP_RGB[1]
        for (c in 0 until 3) assertEquals((a[c] + b[c]) / 2.0, mid[c], tol)
        // quarter point
        val q = VizColors.ramp(0.35f * 0.25f)
        for (c in 0 until 3) assertEquals(a[c] + (b[c] - a[c]) * 0.25, q[c], tol)
    }

    @Test fun rampClampsOutsideRange() {
        val lo = VizColors.ramp(0f); val hi = VizColors.ramp(1f)
        val below = VizColors.ramp(-2f); val above = VizColors.ramp(3f)
        for (c in 0 until 3) {
            assertEquals(lo[c], below[c], 0.0)
            assertEquals(hi[c], above[c], 0.0)
        }
    }

    @Test fun argbIntsMatchFloatStops() {
        val c = VizColors.rampArgb(0f)
        assertEquals(0xFF, (c ushr 24) and 0xFF)
        assertEquals(0.20 * 255, ((c ushr 16) and 0xFF).toDouble(), 1.0)
        assertEquals(0.30 * 255, ((c ushr 8) and 0xFF).toDouble(), 1.0)
        assertEquals(0.48 * 255, (c and 0xFF).toDouble(), 1.0)
        assertEquals(VizColors.UNKNOWN, VizColors.argb(0.42, 0.42, 0.45))
    }

    @Test fun fixedPaletteConstantsAndTrailFade() {
        assertEquals(0xFF808080.toInt(), VizColors.argb(0.5, 0.5, 0.5))
        assertEquals(VizColors.argb(0.10, 0.10, 0.12), VizColors.trailArgb(0f))
        assertEquals(VizColors.DRONE, VizColors.trailArgb(1f))
        assertEquals(0.015, red(VizColors.BACKGROUND), tol)
    }

    private fun red(c: Int): Double = ((c ushr 16) and 0xFF) / 255.0
}
