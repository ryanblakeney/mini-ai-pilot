package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan

/**
 * FOL-1 visibility(): pure CONE * LOS semantics (FOL1 design contract B), painted on the
 * hand-made TestGrid like the other Plan3d* scoring tests.
 */
class VisibilityTest {

    private val camLevel = FollowCam(67f, 0f)          // pitch 0 keeps cone tests axis-symmetric
    private val longRange = 50f                         // effectively "no range cap" for cone tests

    private fun freeLine(grid: TestGrid, n0: Float, n1: Float, d: Float) =
        grid.box(n0 - 1f, n1 + 1f, -0.5f, 0.5f, d - 0.5f, d + 0.5f, CellState.FREE)

    @Test fun goalDeadAheadFreeCorridorScoresOne() {
        val g = TestGrid()
        freeLine(g, 0f, 5f, -1f)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f), camLevel, longRange, 0L)
        assertEquals(1f, s, 1e-6f)
    }

    @Test fun outsideHorizontalConeIsZero() {
        val g = TestGrid()
        freeLine(g, 0f, 5f, -1f)
        g.box(-1f, 6f, -1f, 6f, -1.5f, -0.5f, CellState.FREE)
        // 45 deg off-axis > hfov/2 = 33.5 deg
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 4f, -1f), camLevel, longRange, 0L)
        assertEquals(0f, s, 0f)
    }

    @Test fun outsideVerticalFovIsZero() {
        val g = TestGrid()
        // pitch 0: a goal 25 deg BELOW the optical axis is outside vhalf = atan(tan(33.5)*252/448) = 20.4 deg
        val drop = 4f * tan(Math.toRadians(25.0)).toFloat()
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f + drop), camLevel, longRange, 0L)
        assertEquals(0f, s, 0f)
        // 15 deg below IS inside (UNKNOWN grid -> LOS fraction, but strictly > 0 needs free space; paint it)
        val g2 = TestGrid()
        freeLine(g2, 0f, 5f, -1f)
        g2.box(-1f, 6f, -0.5f, 0.5f, -1f, 0f, CellState.FREE)
        val drop2 = 4f * tan(Math.toRadians(15.0)).toFloat()
        val s2 = visibility(g2, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f + drop2), camLevel, longRange, 0L)
        assertTrue("15 deg below a pitch-0 axis is inside the 20.4 deg vertical half-FOV, got $s2", s2 > 0f)
    }

    @Test fun occupiedOnRayZeroesImmediately() {
        val g = TestGrid()
        freeLine(g, 0f, 5f, -1f)
        g.box(2f, 2.25f, -0.25f, 0.25f, -1.25f, -0.75f, CellState.OCCUPIED)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f), camLevel, longRange, 0L)
        assertEquals(0f, s, 0f)
    }

    @Test fun first0p6MetresAreSkipped() {
        val g = TestGrid()
        freeLine(g, 0f, 5f, -1f)
        // OCC cell at n=0.3..0.55 sits within the camera's own 0.6 m shadow band -> ignored
        g.box(0.3f, 0.55f, -0.25f, 0.25f, -1.25f, -0.75f, CellState.OCCUPIED)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f), camLevel, longRange, 0L)
        assertEquals(1f, s, 1e-6f)
    }

    @Test fun unknownCountsNotFreeButKeepsGradient() {
        val g = TestGrid()
        // FREE only on the first half of the ray; the far half stays UNKNOWN (never painted)
        g.box(0f, 2.25f, -0.5f, 0.5f, -1.5f, -0.5f, CellState.FREE)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(4f, 0f, -1f), camLevel, longRange, 0L)
        assertTrue("mixed free/unknown keeps a gradient, got $s", s > 0.1f && s < 0.9f)
    }

    @Test fun goalBehindCameraIsZero() {
        val g = TestGrid()
        freeLine(g, -5f, 0f, -1f)
        assertEquals(0f, visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(-3f, 0f, -1f), camLevel, longRange, 0L), 0f)
    }

    @Test fun losMarchStopsAtLosRange() {
        val g = TestGrid()
        // FREE up to n=7.0; OCCUPIED just beyond the 6.5 m march end (from cam at n=0.3 the march
        // stops at s=6.5 -> n=6.8, still inside the FREE region) — the OCC cell must NOT be seen.
        freeLine(g, 0f, 7f, -1f)
        g.box(7.1f, 7.3f, -0.25f, 0.25f, -1.25f, -0.75f, CellState.OCCUPIED)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(10f, 0f, -1f), camLevel, 6.5f, 0L)
        assertEquals(1f, s, 1e-6f)
    }

    @Test fun downwardPitchSeesGroundPointOnAxis() {
        // pitch -15 (the bridge gimbal): a point 4 m ahead and 4*tan15 below the pose sits ON the
        // optical axis -> cone pass (UNKNOWN grid makes the LOS fraction 0, so test via comparison
        // with an off-axis point that must be worse/equal zero cone).
        val cam = FollowCam(67f, -15f)
        val g = TestGrid()
        val drop = 4f * tan(Math.toRadians(15.0)).toFloat()
        val onAxis = RoutePoint(4.3f, 0f, -1f + drop)
        // paint a fully FREE cone so an axis pass measures 1
        g.box(-0.5f, 5f, -0.5f, 0.5f, -1.5f, 0.8f, CellState.FREE)
        val s = visibility(g, RoutePoint(0f, 0f, -1f), 0f, onAxis, cam, longRange, 0L)
        assertEquals(1f, s, 1e-6f)
    }

    @Test fun legacyFrozenStubSignatureStillZeroesOffCone() {
        // ScoringTest pins the 5-arg stub: it delegates with the locked defaults (hfov 67, pitch -15).
        val g = TestGrid()
        freeLine(g, 0f, 6f, -1f)
        assertEquals(0f, visibility(g, RoutePoint(0f, 0f, -1f), 0f, RoutePoint(5f, 5f, -1f), 0L), 0f)
    }
}
