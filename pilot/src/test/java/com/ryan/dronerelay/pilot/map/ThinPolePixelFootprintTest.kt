package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan

/**
 * PLAN-3Db (t_2875e54f) geometry check: the 5-12 cm poles that crashed eval_full6 must survive
 * as PIXELS before any pooling can destroy them. Pinhole footprint of a 5 cm wide pole at
 * distance d: pixels = f * 0.05 / d.
 *
 * NEW PLAN-3Db optics (phone parity): fx = 448 / (2 * tan(33.5 deg)) ~= 338.4 at 448 px wide,
 * depth sent natively (pool factor 1x1) — a 5 cm pole at 5 m spans ~3.4 px, >= 3 px, so a
 * native-cell ray sees it with margin (and nothing is median-pooled away anymore).
 *
 * OLD contract (192-wide grid, FIX G era): the same 67 deg HFOV at 192 px is
 * fx = 192 / (2 * tan(33.5 deg)) ~= 145.0 -> the same pole is only ~1.4 px wide at 5 m —
 * sub-cell, exactly the blind spot the thin-pole crashes came from (and the old 90 deg fov
 * 192-wide grid was worse still: fx = 96 -> ~1.0 px before the 5x5 median even ran).
 */
class ThinPolePixelFootprintTest {

    private fun focal(widthPx: Int, hfovDeg: Double): Double =
        widthPx / (2.0 * tan(Math.toRadians(hfovDeg) / 2.0))

    private fun polePixels(focalPx: Double, poleM: Double, distM: Double): Double =
        focalPx * poleM / distM

    @Test fun fiveCmPoleAt5mIsAtLeastThreePixelsAt448Native() {
        val f448 = focal(448, 67.0)
        assertTrue("fixture: f ~= 338.4 (was $f448)", Math.abs(f448 - 338.4) < 0.1)
        val px = polePixels(f448, 0.05, 5.0)
        assertTrue("5 cm pole at 5 m must span >= 3 px at f=338.4 (got $px)", px >= 3.0)
        assertTrue("got $px px", px < 4.0)                          // ~3.4 px, sanity bound
    }

    @Test fun samePoleWasSubPixelOnTheOld192WideGrid() {
        // same 67 deg optics scaled to the old 192-wide D grid: ~1.4 px at 5 m — BELOW 2 px,
        // i.e. no guaranteed second column, and the FIX G 5x5 median could erase it entirely.
        val f192 = focal(192, 67.0)
        val px = polePixels(f192, 0.05, 5.0)
        assertTrue("old 192-wide f gives ~1.4 px (got $px)", Math.abs(px - 1.45) < 0.05)
        assertTrue("must stay sub-2px for the historical claim", px < 2.0)
    }
}
