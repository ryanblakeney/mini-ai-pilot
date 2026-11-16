package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 6 (docs/MAP1_GUIDE.md): one frame + one pose -> update(). Wall frame marks a column
 * OCCUPIED at the right range with FREE ahead of it and nothing behind; sky marks FREE only to
 * maxRay; sub-minRay junk and invalid (NaN) poses write nothing at all.
 */
class Map1Step6RayCastTest {
    private val fx = 42.7f
    private val pose = GridPose(0L, 0f, 0f, -1.5f, 0f, 0f)
    private val corridor = CenterBox(1.5f, 3.0f, -0.25f, 0.25f, -1.75f, -1.25f)

    private fun frame(v: Float) = DepthFrame(0L, 64, 36, fx, fx, 32f, 18f, FloatArray(64 * 36) { v })
    private fun gridWith(v: Float): RollingGrid = RollingGrid().apply { update(pose, frame(v)) }

    @Test fun wallFrameMarksOccupiedAtTheRightRangeWithFreeBeforeIt() {
        val g = gridWith(6.5f)
        val hit = Map1Fixtures.countStates(g, CenterBox(6.0f, 6.75f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertTrue("the 6.5 m hit must land in the n[6.0,6.75) band (saw ${hit.occupied})", hit.occupied >= 1)
        val before = Map1Fixtures.countStates(g, corridor, 0L)
        assertTrue("corridor before the wall: >=80% FREE (saw ${before.free}/${before.total})", before.free >= 0.8 * before.total)
        val behind = Map1Fixtures.countStates(g, CenterBox(7.5f, 9.0f, -0.5f, 0.5f, -2.0f, -1.0f), 0L)
        assertEquals("nothing may be written behind the wall", 0, behind.occupied)
    }

    @Test fun skyFrameMarksFreeOnlyUpToMaxRay() {
        val g = gridWith(Float.POSITIVE_INFINITY)
        val nearMax = Map1Fixtures.countStates(g, CenterBox(28.5f, 29.25f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertTrue("FREE cells must exist near maxRay on the centre line", nearMax.free >= 1)
        assertEquals("sky never marks OCCUPIED", 0, g.occupiedCount(0L))
        val beyond = Map1Fixtures.countStates(g, CenterBox(30.75f, 33.75f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertEquals("memory ends at maxRay: no FREE beyond a 30.75 m centre", 0, beyond.free)
    }

    @Test fun subMinRayJunkTrustsNothing() {
        val g = gridWith(0.1f) // below cfg.minRayM -> every ray is skipped
        assertEquals(0, g.occupiedCount(0L))
        val near = Map1Fixtures.countStates(g, CenterBox(1.0f, 3.0f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertEquals("nothing written for near-plane junk", 0, near.free)
        assertEquals(0, near.occupied)
    }

    @Test fun invalidPoseLeavesTheGridUntouched() {
        val g = RollingGrid()
        g.update(GridPose(0L, Float.NaN, 0f, -1.5f, 0f, 0f), frame(6.5f))
        assertEquals(0, g.occupiedCount(0L))
        assertEquals("corridor stays UNKNOWN after a NaN-pose update", CellState.UNKNOWN, g.query(2.125f, -0.125f, -1.375f, 0L))
    }
}
