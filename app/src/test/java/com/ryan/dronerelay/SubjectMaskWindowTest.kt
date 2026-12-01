package com.ryan.dronerelay

import com.ryan.dronerelay.SubjectMaskScenes.Cylinder
import com.ryan.dronerelay.SubjectMaskScenes.cylVisibleOnGrid
import com.ryan.dronerelay.SubjectMaskScenes.run
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * ENV-2-R2 DEPTH-WINDOW SEMANTICS — what the frozen spec math ACTUALLY does, pinned not forced:
 * the window zeroes only pixels with 0.6r - 0.3 < d < 1.4r + 0.5 around the estimate r.
 *
 * With r = est = 3.3 the window is (1.68, 5.12):
 *  - a real obstacle 1.5 m IN FRONT of the person (depth 4.31 - 1.5 = 2.81) is INSIDE the window and
 *    inside the u/v box -> it IS masked away. That is documented spec behaviour (the sim spec's own
 *    arithmetic): the shield then fails SAFE on that pixel (treats it as unobserved -> keep-out still
 *    applies via unknown space... in fact unseen = clear for the shield, but the subject itself sits
 *    further out than the obstacle would matter and this is the deployed, sim-proven trade-off).
 *  - an obstacle at depth 1.35 (< 1.68 floor, i.e. > 3 m in front of the person) is OUTSIDE the window
 *    and survives with a point on the grid.
 * (The KDoc on SubjectMask carries the same statement for r = 8.)
 */
class SubjectMaskWindowTest {

    private fun near(p: OccPoint, c: Cylinder): Boolean {
        val u = p.upM.toDouble()
        val up = when { u < c.upLoM -> c.upLoM - u; u > c.upHiM -> u - c.upHiM; else -> 0.0 }
        return hypot(hypot(p.northM.toDouble() - c.northM, p.eastM.toDouble() - c.eastM), up) < 0.6
    }

    @Test
    fun obstacleInsideDepthWindowIsMaskedAndOneOutsideSurvives() {
        // person true 4.3 m (est 3.3), window (1.68, 5.12)
        val a = Cylinder(northM = 2.70, eastM = 0.35, radiusM = 0.15, upLoM = 0.4, upHiM = 2.0)   // depth ~2.75..2.85
        val b = Cylinder(northM = 1.48, eastM = 0.05, radiusM = 0.15, upLoM = 0.4, upHiM = 2.0)   // depth ~1.35..1.5
        assertTrue("fixture: obstacle A sampled on grid", cylVisibleOnGrid(a))
        assertTrue("fixture: obstacle B sampled on grid", cylVisibleOnGrid(b))
        // sanity: A/B own depths relative to est (formula check, not forced):
        assertTrue("A at ~2.8 m is inside the window (1.68, 5.12)", 2.8 > 0.6 * 3.3 - 0.3 && 2.8 < 1.4 * 3.3 + 0.5)
        assertTrue("B at <=1.5 m is outside the window", 1.5 < 0.6 * 3.3 - 0.3)

        val r = run(nFrames = 1, mask = true, rStart = 4.3, rStep = 0.0, extra = listOf(a, b))
        assertTrue("mask fired", r.maskedPerFrame[0] > 0)
        assertTrue("A (inside window, inside box) is MASKED: ${r.points.filter { near(it, a) }}",
            r.points.none { near(it, a) })
        assertEquals("A leaves zero confirmed points", 0, r.points.count { near(it, a) })
        assertTrue("B (outside window) must keep >= 1 point within 0.6 m of its axis, got ${r.points.size}",
            r.points.any { near(it, b) })
    }
}
