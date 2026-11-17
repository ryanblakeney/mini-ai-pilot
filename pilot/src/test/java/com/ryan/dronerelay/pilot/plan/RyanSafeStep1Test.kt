package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * RYAN-SAFE step 1 — in a known-free room a slow commit IS safe: the whole swept braking
 * line (straight along the heading, length v*0.4 + v^2/(2*2.0), cells within 0.3 m) is FREE,
 * so backupSafe must say true. Red until backupSafe() stops TODO-ing: work SAFE_GUIDE.md step 1.
 */
class RyanSafeStep1Test {
    @Test fun freeRoomSlowCommitIsSafe() {
        val grid = FixtureGrids.freeRoom()
        assertTrue(RyanSafeCheck().backupSafe(grid, 0f, 0f, -1f, 1.0f, 0f, 0f, 0L))
        assertTrue(RyanSafeCheck().backupSafe(grid, 0f, 0f, -1f, 0.6f, 0.6f, 0f, 0L))
    }
}
