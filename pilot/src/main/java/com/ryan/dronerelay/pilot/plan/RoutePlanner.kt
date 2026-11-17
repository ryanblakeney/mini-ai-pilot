package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.hypot

/**
 * Layer 1 seam (PLAN3DA_DECISIONS): grid-aware route generation.
 * RYAN-ASTAR implements this in RyanAstar.kt; StraightLineRoute is the neutral placeholder
 * that keeps everything downstream (scoring, PilotPlanner, logging) testable until then.
 */
interface RoutePlanner {
    /**
     * Route from the current state toward the goal, avoiding what the grid knows.
     * Return an empty list if no route is found. The first point is where the drone is headed
     * now (planners typically repeat the current position so carrotAlong starts there).
     */
    fun route(grid: GridView, from: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float, nowMs: Long): List<RoutePoint>
}

/** Placeholder planner: ignores the grid, just points straight at the goal. */
class StraightLineRoute : RoutePlanner {
    override fun route(grid: GridView, from: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float, nowMs: Long): List<RoutePoint> =
        listOf(RoutePoint(goalNorth, goalEast, goalDown))
}

/**
 * Walk `alongM` metres along the polyline defined by route itself (start = route[0], then each
 * leg to the next point — `from` is NOT prepended; callers pass the point they stand on as
 * route[0]) and return the interpolated point there. Overshoot clamps to the route end;
 * an empty route returns `from` unchanged.
 */
fun carrotAlong(route: List<RoutePoint>, from: RoutePoint, alongM: Float): RoutePoint {
    if (route.isEmpty()) return from
    var remaining = alongM
    var prev = route[0]
    for (i in 1 until route.size) {
        val next = route[i]
        val leg = hypot((next.north - prev.north).toDouble(), (next.east - prev.east).toDouble()).toFloat()
        if (leg > 1e-9f) {
            if (remaining <= leg) {
                val t = (remaining / leg).toFloat()
                return RoutePoint(
                    prev.north + t * (next.north - prev.north),
                    prev.east + t * (next.east - prev.east),
                    prev.down + t * (next.down - prev.down),
                )
            }
            remaining -= leg
        }
        prev = next
    }
    return route.last()
}
