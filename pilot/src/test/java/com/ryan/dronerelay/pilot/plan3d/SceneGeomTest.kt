package com.ryan.dronerelay.pilot.plan3d

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** pointBoxDistance: signed surface distance + the eval crash margin (DRONE_CONTACT_M 0.65). */
class SceneGeomTest {

    // 1x1x1 box centred at the origin (n, e, d axes)
    private val unit = Box(0f, 0f, 0f, 1f, 1f, 1f)

    @Test fun centreIsInsideAndNegative() {
        assertEquals(-0.5f, pointBoxDistance(0f, 0f, 0f, unit), 1e-6f)
    }

    @Test fun exactlyOnSurfaceIsZero() {
        assertEquals(0f, pointBoxDistance(0.5f, 0f, 0f, unit), 1e-6f)   // north face
        assertEquals(0f, pointBoxDistance(0f, 0f, -0.5f, unit), 1e-6f)  // top face (d = -0.5)
    }

    @Test fun straightAheadOfNorthFace() {
        assertEquals(1.0f, pointBoxDistance(1.5f, 0f, 0f, unit), 1e-6f) // face at n=0.5, point at 1.5
    }

    @Test fun belowTheBoxOnDownAxis() {
        // box spans d in [-0.5, 0.5]; point below at d=2 => gap 1.5
        assertEquals(1.5f, pointBoxDistance(0f, 0f, 2f, unit), 1e-6f)
    }

    @Test fun diagonalCornerUsesEuclideanGaps() {
        // point (1, 1, 1): gaps (0.5, 0.5, 0.5) => sqrt(0.75)
        assertEquals(0.8660254f, pointBoxDistance(1f, 1f, 1f, unit), 1e-5f)
    }

    @Test fun edgeOutsideTwoAxesOnly() {
        // point (0, 0.8, 2.0): gaps e=0.3, d=1.5 => hypot = 1.5297
        assertEquals(1.5297059f, pointBoxDistance(0f, 0.8f, 2f, unit), 1e-5f)
    }

    @Test fun crashMarginExpandsEveryFaceBy65cm() {
        assertEquals(0.65f, pointBoxDistance(1.15f, 0f, 0f, unit), 1e-6f)     // 0.65 past the face at 0.5
        assertTrue(pointBoxDistance(1.149f, 0f, 0f, unit, 0.65f) < 0f)         // inside expanded -> contact
        assertTrue(pointBoxDistance(1.2f, 0f, 0f, unit, 0.65f) > 0f)           // 1.2 > 0.5+0.65=1.15 -> clear
        assertEquals(0f, pointBoxDistance(1.15f, 0f, 0f, unit, 0.65f), 1e-6f)  // exactly on expanded face
    }

    @Test fun minClearancePicksTheClosestBox() {
        val far = Box(10f, 0f, 0f, 1f, 1f, 1f)
        val near = Box(2f, 0f, 0f, 1f, 1f, 1f)
        assertEquals(1.5f, minBoxClearance(0f, 0f, 0f, listOf(far, near)), 1e-6f)   // near face at n=1.5
        assertTrue(minBoxClearance(0f, 0f, 0f, emptyList()).isInfinite())
    }
}
