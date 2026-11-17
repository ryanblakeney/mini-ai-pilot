package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.plan3d.Box
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * E (measurement): gtPolylineMinClearanceM against the seed-5000 thin-pole fixture
 * (0.12 x 0.12 x 5.0 m at (1.80, 1.24, cz -4.7) — plan3d_scenes.json). 0.0 inside, > 0 outside.
 */
class Plan3dGtTest {

    private val pole = Box(1.80f, 1.24f, -4.7f, 0.12f, 0.12f, 5.0f)
    private val boxes = listOf(pole)

    @Test fun insidePoleReturnsZero() {
        val centre = listOf(doubleArrayOf(1.80, 1.24, -4.7))
        assertEquals(0.0, gtPolylineMinClearanceM(centre, boxes), 1e-9)
        // 5 cm inside the east face (eMax = 1.30): still clamped to 0.0
        assertEquals(0.0, gtPolylineMinClearanceM(listOf(doubleArrayOf(1.80, 1.25, -4.7)), boxes), 1e-9)
    }

    @Test fun outsidePoleReturnsPositive() {
        val clr = gtPolylineMinClearanceM(listOf(doubleArrayOf(3.0, 3.0, -4.7)), boxes)
        assertTrue("expected > 0, got $clr", clr > 0.0)
        // e faces at 1.18/1.30, n faces at 1.74/1.86: gap (3-1.86, 3-1.30, 0) -> sqrt(1.14^2+1.70^2)
        assertEquals(2.0469, clr, 1e-3)
    }

    @Test fun smoke5000CulpritPointMatchesGroundTruth() {
        // the chosen-committed point that sat 0.017 m from the true pole in the 2026-11-17 smoke
        val clr = gtPolylineMinClearanceM(listOf(doubleArrayOf(1.8116, 1.1605, -3.808)), boxes)
        assertEquals(0.0195, clr, 1e-3)
        assertTrue(clr > 0.0 && clr <= 0.65)   // inside the 0.65 crash envelope => violation tick
    }

    @Test fun polylineTakesTheWorstPointAndEmptyIsInfinite() {
        val pts = listOf(doubleArrayOf(5.0, 5.0, -4.7), doubleArrayOf(1.80, 1.24, -4.7))
        assertEquals(0.0, gtPolylineMinClearanceM(pts, boxes), 1e-9)
        assertTrue(gtPolylineMinClearanceM(emptyList(), boxes).isInfinite())
    }
}
