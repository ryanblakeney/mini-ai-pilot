package com.ryan.dronerelay.pilot.plan

import org.junit.Test

/**
 * RYAN-ASTAR step 3 — fog. UNKNOWN cells are passable but cost ~3x, so the planner keeps
 * flying when the map has holes (fixes PLAN-A camping), but when a known-free route of the
 * same length exists it must be the one chosen.
 * Red until route() stops TODO-ing: work ASTAR_GUIDE.md step 3.
 */
class RyanAstarStep3Test {
    @Test fun fogIsPassableAtACostAndStillReachesTheGoal() {
        val grid = FixtureGrids.fogBlock()
        val route = RyanAstar().route(grid, robotAt(0f, 0f, -1f), 6.5f, 0f, -1f, 0L)
        assertRouteReaches(route, 6.5f, 0f, "RYAN-ASTAR step3-fog")
        assertNeverCrossesOccupied(route, grid, "RYAN-ASTAR step3-fog")
    }

    @Test fun equalLengthKnownFreeRouteWinsOverTheFogLane() {
        val grid = FixtureGrids.fogLane()
        val route = RyanAstar().route(grid, robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertRouteReaches(route, 6f, 0f, "RYAN-ASTAR step3-prefer-free")
        assertAllKnownFree(route, grid, "RYAN-ASTAR step3-prefer-free")
    }
}
