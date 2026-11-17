package com.ryan.dronerelay.pilot.plan

import org.junit.Test

/**
 * RYAN-ASTAR step 1 — go around a wall. Fixture: wall at north [4, 4.25) with a gap at
 * east [1, 2.5). The route must thread the gap, end at the goal, and never cross OCCUPIED.
 * Red until route() stops TODO-ing: work ASTAR_GUIDE.md step 1.
 */
class RyanAstarStep1Test {
    @Test fun routeGoesAroundTheWallThroughTheGap() {
        val grid = FixtureGrids.wallWithGap()
        val route = RyanAstar().route(grid, robotAt(0f, 0f, -1f), 6f, 1.75f, -1f, 0L)
        assertRouteReaches(route, 6f, 1.75f, "RYAN-ASTAR step1")
        assertNeverCrossesOccupied(route, grid, "RYAN-ASTAR step1")
    }
}
