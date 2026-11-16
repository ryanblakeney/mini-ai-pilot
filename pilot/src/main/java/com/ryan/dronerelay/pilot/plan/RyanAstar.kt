package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.RobotState

/**
 * RYAN owns this file — work it step by step with ASTAR_GUIDE.md
 * (~/.hermes/plans/fpv-vision/ryan/ASTAR_GUIDE.md). Each step's test is red until the step
 * lands; the red TODO wall is the scoreboard. Do not rename `route` — RoutePlanner is the
 * locked seam (PlanTypes/RoutePlanner.kt).
 */
class RyanAstar : RoutePlanner {
    override fun route(grid: GridView, from: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float, nowMs: Long): List<RoutePoint> =
        TODO("RYAN-ASTAR step 1 — see ASTAR_GUIDE.md")
}
