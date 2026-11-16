package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertTrue
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Shared helpers for the plan tests. The braking-line rule here is EXACTLY the documented
 * contract (PlanConfig: L = 0.4 s, a = 2.0 m/s^2, margin 0.3 m, samples every 0.1 m):
 *   braking path = straight line along the commit heading, length v*L + v^2/(2a);
 *   every cell whose CENTRE is within 0.3 m Euclidean of some sample must be FREE.
 * SAFE_GUIDE.md documents the same rule Ryan implements — test and guide agree by design.
 */

fun robotAt(n: Float, e: Float, d: Float, velN: Float = 0f, velE: Float = 0f): RobotState =
    RobotState(0L, n, e, d, velN, velE, 0f, 0f)

fun assertRouteReaches(route: List<RoutePoint>, goalN: Float, goalE: Float, tag: String) {
    assertTrue("$tag: planner returned an empty route", route.isNotEmpty())
    val last = route.last()
    val d = hypot((last.north - goalN).toDouble(), (last.east - goalE).toDouble())
    assertTrue("$tag: route ends ${"%.2f".format(d)} m from the goal (gate is 1.0 m)", d <= 1.0 + 1e-3)
}

/** No cell CONTAINING a sampled route point (steps of cell/2) may be OCCUPIED. */
fun assertNeverCrossesOccupied(route: List<RoutePoint>, grid: TestGrid, tag: String) {
    assertTrue("$tag: planner returned an empty route", route.isNotEmpty())
    val pts = ArrayList<RoutePoint>()
    pts.add(route.first())
    for (i in 1 until route.size) {
        val a = route[i - 1]
        val b = route[i]
        val leg = hypot((b.north - a.north).toDouble(), (b.east - a.east).toDouble())
        val steps = maxOf(1, ceil(leg / 0.125).toInt())
        for (s in 1..steps) {
            val t = s / steps.toFloat()
            pts.add(RoutePoint(a.north + t * (b.north - a.north), a.east + t * (b.east - a.east), a.down + t * (b.down - a.down)))
        }
    }
    val bad = pts.filter { grid.query(it.north, it.east, it.down, 0L) == CellState.OCCUPIED }
    assertTrue("$tag: ${bad.size} sample point(s) inside OCCUPIED cells, first=${bad.firstOrNull()}", bad.isEmpty())
}

/** Every sampled point (cell/2 steps) must sit in a FREE cell (no UNKNOWN, no OCCUPIED). */
fun assertAllKnownFree(route: List<RoutePoint>, grid: TestGrid, tag: String) {
    assertTrue("$tag: planner returned an empty route", route.isNotEmpty())
    val bad = ArrayList<String>()
    for (i in 0 until route.size) {
        val a = if (i == 0) route[0] else route[i - 1]
        val b = route[i]
        if (i == 0) {
            if (grid.query(b.north, b.east, b.down, 0L) != CellState.FREE) bad.add("$b")
            continue
        }
        val leg = hypot((b.north - a.north).toDouble(), (b.east - a.east).toDouble())
        val steps = maxOf(1, ceil(leg / 0.125).toInt())
        for (s in 1..steps) {
            val t = s / steps.toFloat()
            val p = RoutePoint(a.north + t * (b.north - a.north), a.east + t * (b.east - a.east), a.down)
            if (grid.query(p.north, p.east, p.down, 0L) != CellState.FREE && bad.size < 5) bad.add("$p")
        }
    }
    assertTrue("$tag: ${bad.size} route point(s) not in known-FREE cells: $bad", bad.isEmpty())
}

/** Points along the braking line, every <= 0.1 m from start (inclusive of the stop point). */
fun brakingLineSamples(n0: Float, e0: Float, velN: Float, velE: Float): List<FloatArray> {
    val v = hypot(velN.toDouble(), velE.toDouble())
    val d = v * 0.4 + v * v / (2.0 * 2.0)
    if (d <= 1e-6) return listOf(floatArrayOf(n0, e0))
    val ux = (velN / v).toDouble()
    val ue = (velE / v).toDouble()
    val steps = ceil(d / 0.1).toInt()
    return (0..steps).map { s ->
        val t = minOf(d, s * 0.1)
        floatArrayOf(n0 + (t * ux).toFloat(), e0 + (t * ue).toFloat())
    }
}

/** Check the documented braking contract; returns null when clean, else the first violation. */
fun brakingContractViolation(grid: TestGrid, n0: Float, e0: Float, velN: Float, velE: Float): String? {
    val cell = 0.25f
    for ((si, s) in brakingLineSamples(n0, e0, velN, velE).withIndex()) {
        val ci = floorDiv(s[0], cell)
        val cj = floorDiv(s[1], cell)
        for (di in -2..2) for (dj in -2..2) {
            val cn = (ci + di) * cell + cell / 2f
            val ce = (cj + dj) * cell + cell / 2f
            if (hypot((cn - s[0]).toDouble(), (ce - s[1]).toDouble()) <= 0.3 + 1e-4 &&
                grid.query(cn, ce, -1f, 0L) != CellState.FREE) {
                return "sample $si ${s.joinToString()} centre ($cn,$ce) not FREE (${grid.query(cn, ce, -1f, 0L)})"
            }
        }
    }
    return null
}

private fun floorDiv(v: Float, cell: Float): Int = kotlin.math.floor(v / cell).toInt()

/** Inverse of the braking rule: the max v with v*L + v^2/(2a) = free - margin (L=0.4, a=2, margin 0.5). */
fun vRule(freeDistance: Float): Float =
    ((-1.6 + kotlin.math.sqrt(2.56 + 16.0 * (freeDistance - 0.5))) / 4.0).toFloat()

fun headingVel(v: Float, headingDeg: Float): Pair<Float, Float> =
    (v * cos(Math.toRadians(headingDeg.toDouble())).toFloat()) to (v * sin(Math.toRadians(headingDeg.toDouble())).toFloat())
