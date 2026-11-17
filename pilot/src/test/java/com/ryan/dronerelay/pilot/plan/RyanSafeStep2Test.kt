package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * RYAN-SAFE step 2 — an OCCUPIED wall closer than the braking distance makes the commit
 * unsafe. At 1.5 m/s the stop line runs to 1.5*0.4 + 1.5^2/(2*2.0) = 1.16 m; a wall face at
 * 1.0 m is inside it (even the 0.3 m margin reaches it) -> false. A slow commit still true.
 * Red until backupSafe() stops TODO-ing: work SAFE_GUIDE.md step 2.
 */
class RyanSafeStep2Test {
    private fun gridWithWallAt(nFace: Float): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(nFace, nFace + 0.25f, -1f, 1f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    @Test fun wallInsideTheBrakingDistanceIsUnsafe() {
        val grid = gridWithWallAt(1.0f)
        assertFalse(RyanSafeCheck().backupSafe(grid, 0f, 0f, -1f, 1.5f, 0f, 0f, 0L))
    }

    @Test fun slowCommitStaysSafeBeforeTheSameWall() {
        val grid = gridWithWallAt(1.0f)
        assertTrue(RyanSafeCheck().backupSafe(grid, 0f, 0f, -1f, 0.5f, 0f, 0f, 0L))
    }
}
