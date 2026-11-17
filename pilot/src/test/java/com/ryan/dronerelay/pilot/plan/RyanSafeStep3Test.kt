package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * RYAN-SAFE step 3 — maxSafeSpeed implements the speed rule: the biggest v with
 * v*L + v^2/(2a) <= freeDistance - 0.5 (L = 0.4 s, a = 2.0 m/s^2), measured to the first
 * non-FREE cell straight ahead. Tests allow 10 % slop for how "free distance" is measured
 * (cell face vs centre); the value must also grow with more free distance.
 * Red until maxSafeSpeed() stops TODO-ing: work SAFE_GUIDE.md step 3.
 */
class RyanSafeStep3Test {
    private fun gridWithWallAt(nFace: Float): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(nFace, nFace + 0.25f, -1f, 1f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    @Test fun speedMatchesTheRuleWithinTenPercent() {
        val checker = RyanSafeCheck()
        for (d in listOf(2.0f, 2.5f, 4.0f)) {
            val v = checker.maxSafeSpeed(gridWithWallAt(d), 0f, 0f, -1f, 0f, 0L)
            val expected = vRule(d)
            assertTrue("free=$d: got v=$v, rule says $expected", abs(v - expected) <= 0.10f * expected)
        }
    }

    @Test fun moreFreeDistanceNeverMeansLessSpeed() {
        val checker = RyanSafeCheck()
        val v1 = checker.maxSafeSpeed(gridWithWallAt(2.0f), 0f, 0f, -1f, 0f, 0L)
        val v2 = checker.maxSafeSpeed(gridWithWallAt(2.5f), 0f, 0f, -1f, 0f, 0L)
        val v3 = checker.maxSafeSpeed(gridWithWallAt(4.0f), 0f, 0f, -1f, 0f, 0L)
        assertTrue("must grow with free distance: $v1 < $v2 < $v3", v1 < v2 && v2 < v3)
    }
}
