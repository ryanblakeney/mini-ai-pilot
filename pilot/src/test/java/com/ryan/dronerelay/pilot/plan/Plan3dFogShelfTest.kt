package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * FIX 3 (t_bd5a3add): fog that TOUCHES a known obstacle is not committable.
 *
 * Fixture isolated from the smoke16 seed-5000 crash (box_contact, gt_min=0.411): A* aimed the
 * drone at a ~0.75 m gap between pole columns that read UNKNOWN at planning time (admissible-
 * fog design, unknownCostFactor 3.0 untouched) and only MATERIALIZED as OCCUPIED after the
 * commitment, so the swept box clipped a pole axis. The commit gate can only certify known
 * occupancy — UNKNOWN cells adjacent (8-neighborhood) to OCCUPIED cells must count as hostile
 * when committing motion into/alongside them, while open fog away from mapped obstacles stays
 * passable (dead-end escapes, fogLane/fogBlock semantics).
 */
class Plan3dFogShelfTest {

    private val margin = 0.9f                       // the smoke16 --plan-contact-m 0.9 setting
    private val envCfg = PlanConfig(crashContactM = margin)

    // ---- unit semantics of the veto itself (CrashEnvelope.pointHostileFogClear) ----

    /** A known-free slab around a lone OCC cell: no UNKNOWN neighbour exists -> nothing hostile. */
    @Test fun freeBesideKnownObstacleStaysCommittable() {
        val g = TestGrid()
        g.box(-2f, 2f, -2f, 2f, -2f, 0f, CellState.FREE)
        g.set(0.125f, 0.125f, -1f, CellState.OCCUPIED)
        assertTrue("envelope baseline: 1.0 m from a lone OCC cell must be OCC-clear",
            CrashEnvelope.pointClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f))
        assertTrue("known-free shelf beside an obstacle must stay committable",
            CrashEnvelope.pointHostileFogClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f))
    }

    /** One UNKNOWN cell directly between the obstacle and the probe point becomes hostile. */
    @Test fun fogTouchingKnownObstacleBlocksCommit() {
        val g = TestGrid()
        g.box(-2f, 2f, -2f, 2f, -2f, 0f, CellState.FREE)
        g.set(0.125f, 0.125f, -1f, CellState.OCCUPIED)
        g.set(0.375f, 0.125f, -1f, CellState.UNKNOWN)   // unmapped cell touching the mapped one
        assertTrue("the OCC envelope alone must NOT see anything wrong here (1.0 m > 0.9)",
            CrashEnvelope.pointClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f))
        assertFalse("UNKNOWN cell adjacent to OCCUPIED within margin must veto commitment",
            CrashEnvelope.pointHostileFogClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f))
        assertFalse("the annulus fast path (OCC certificate valid here: nearest OCC at 1.0 m) must agree",
            CrashEnvelope.pointHostileFogClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f, margin))
    }

    /** The same fog cell on the FAR side of the obstacle cannot reach the probe (radius rule). */
    @Test fun fogShelfIsRadiusBounded() {
        val g = TestGrid()
        g.box(-2f, 2f, -2f, 2f, -2f, 0f, CellState.FREE)
        g.set(0.125f, 0.125f, -1f, CellState.OCCUPIED)
        g.set(-0.125f, 0.125f, -1f, CellState.UNKNOWN)  // adjacent, but 1.25 m (> 0.9) from the point
        assertTrue("fog shelf only blocks within crashContactM of the fog cell itself",
            CrashEnvelope.pointHostileFogClear(g, 1.25f, 0.125f, -1f, margin, 0L, 0.25f))
    }

    /** Open fog (UNKNOWN far from any OCCUPIED cell) stays passable — dead-end escape design. */
    @Test fun openFogAwayFromObstaclesStaysCommittable() {
        val g = TestGrid()
        g.box(-2f, 2f, -2f, 2f, -2f, 0f, CellState.FREE)
        g.set(0.125f, 0.125f, -1f, CellState.OCCUPIED)
        g.box(3f, 4f, -2f, 2f, -2f, 0f, CellState.UNKNOWN)   // fog band, known-free gap before it
        assertTrue("open fog must remain passable per the admissible-fog design",
            CrashEnvelope.pointHostileFogClear(g, 3.125f, 0.125f, -1f, margin, 0L, 0.25f))
    }

    // ---- the materialization regression (smoke16 seed5000 mirror) ----

    /**
     * Smoke16-seed5000 geometry, cell-tiled and honest about what the shelf rule can certify.
     * Mapped fragment = pole A OCCUPIED cells at north [3.75,4.25) x east [-1.25,-1.0); the gap
     * cell east [-1.0,-0.75) at the same north band reads UNKNOWN (punched out of the known-free
     * room) directly touching the fragment — the smoke16 materialization signature: the unmapped
     * pole materialized in steps starting at the mapped border (6 UNKNOWN-cycle rejections in
     * the live log; gate-leak test: the thin pole mapped ~0.4 m off its true axis). Goal
     * (6.5, -0.875, -1) sits straight beyond the gap. At cycle 6 the gap MATERIALIZES OCCUPIED.
     * A cell-tiled 0.75 m gap would leave a 0.75 m band the one-hop shelf (rule as decided:
     * UNKNOWN ADJACENT to OCCUPIED) cannot honestly certify — the materialization handoff must
     * be cell-adjacent for envelope+shelf to share one veto edge: cells fogged-adjacent to the
     * fragment are vetoed by the shelf at q1 and by the envelope at q2 at the SAME boundary.
     *
     * Without FIX 3 the envelope-only gate commits the goal-hugging corridor at east ~ -0.09
     * (0.66 m from the materialized pole axis -> the smoke16 clip class). With FIX 3 every
     * committed polyline keeps >= crashContactM from both poles at EVERY cycle and the planner
     * honestly arrives the long way (or stalls) — never clips.
     */
    @Test fun materializedPoleGapIsNeverClipped() {
        val poleA = Box(4.0f, -1.125f, -1.375f, 0.5f, 0.25f, 3.25f)     // n[3.75,4.25) e[-1.25,-1.0)
        val poleB = Box(4.0f, -0.875f, -1.375f, 0.5f, 0.25f, 3.25f)     // fog gap, MATERIALIZED at cycle 6
        val boxes = listOf(poleA, poleB)

        fun fogGapGrid(): TestGrid {
            val g = FixtureGrids.freeRoom()
            g.box(3.75f, 4.25f, -1.25f, -1.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
            g.box(3.75f, 4.25f, -1.0f, -0.75f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.UNKNOWN)
            return g
        }

        var t = 0L
        val g = fogGapGrid()
        val planner = PilotPlanner(g, envCfg, RyanAstar(), RyanSafeCheck()) { t }
        var n = 0f; var e = 0f; var yaw = 0f
        var arrived = false; var sawStuck = false; var committed = 0
        var fogRejections = 0
        var minClear = Float.MAX_VALUE; var worst = "-"
        var minClearPreMat = Float.MAX_VALUE
        val materializeAtCycle = 6
        val cycles = 160
        for (i in 0 until cycles) {
            if (i == materializeAtCycle) {
                g.box(3.75f, 4.25f, -1.0f, -0.75f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
                println("[fogshelf] t=${"%.1f".format(t / 1000.0)}s gap MATERIALIZED as OCCUPIED pole B")
            }
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, 6.5f, -0.875f, -1f, t)
            fogRejections += planner.rejFog
            o.chosen?.let { ch ->
                committed++
                assertNeverCrossesOccupied(ch, g, "cycle $i chosen")
                for (p in denseSample(ch)) {
                    val c = minBoxClearance(p.north, p.east, p.down, boxes)
                    if (c < minClear) { minClear = c; worst = "cycle $i p=(" + "%.2f".format(p.north) + "," + "%.2f".format(p.east) + ")" }
                    if (i < materializeAtCycle && c < minClearPreMat) minClearPreMat = c
                }
            }
            if (o.behavior == Behavior.STUCK) sawStuck = true
            if (o.behavior == Behavior.ARRIVE) { arrived = true; break }
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f; if (yaw < 0f) yaw += 360f
            t += 500L
        }
        println("[fogshelf] arrived=$arrived sawStuck=$sawStuck committed=$committed fog_rejections=$fogRejections " +
            "min_clr=${"%.3f".format(minClear)} m at $worst (pre-materialization min ${"%.3f".format(minClearPreMat)} m)")

        assertTrue("no committed polyline point may approach either pole closer than crashContactM " +
            "(worst ${"%.3f".format(minClear)} m at $worst) — clipping the materialized pole is the " +
            "smoke16 seed5000 box_contact failure", minClear >= margin - 0.02f)
        assertTrue("the honest outcome must be chosen over clipping: arrived=$arrived sawStuck=$sawStuck",
            arrived || sawStuck)
    }

    /**
     * Open fog stays passable at the ROUTE level (kept-green guarantee): the fogBlock wall is
     * UNKNOWN across the room with OCCUPIED caps only at the far east edges, so its middle is
     * open fog (no UNKNOWN cell touches an OCCUPIED one there). A* must still route straight
     * through it (unknownCostFactor design untouched by FIX 3) and the walk may only be vetoed
     * by the shelf where fog touches the caps — a straight-line crossing must see zero fog
     * rejections. (Commit-level: RyanSafeCheck's known-free braking rule, not FIX 3, governs
     * how far motion into open fog commits; that semantics is pre-existing and untouched.)
     */
    @Test fun routeThroughOpenFogStillAllowedAndSeesNoShelf() {
        val g = FixtureGrids.fogBlock()
        val route = RyanAstar(PlanConfig(crashContactM = margin)).route(
            g, robotAt(0f, 0f, -1f), 6.5f, 0f, -1f, 0L)
        assertRouteReaches(route, 6.5f, 0f, "fogBlock open-fog route")
        assertTrue("the route must actually cross the fog band (no waypoint inside n[3,5))",
            route.any { it.north > 3f && it.north < 5f })
        // A straight line through the open fog centre gets shelf-cleared at margin 0.9 everywhere:
        var probe = 0f
        var clearAll = true
        while (probe <= 6.5f) {
            if (!CrashEnvelope.pointHostileFogClear(g, probe, 0f, -1f, margin, 0L, 0.25f)) clearAll = false
            probe += 0.25f
        }
        assertTrue("open fog centre must stay shelf-clear end to end", clearAll)
    }

    /** Interpolate a chosen polyline at cell/2 so cap() straddling cannot hide a near-graze. */
    private fun denseSample(pts: List<RoutePoint>): List<RoutePoint> {
        val out = ArrayList<RoutePoint>()
        out.add(pts.first())
        for (i in 1 until pts.size) {
            val a = pts[i - 1]; val b = pts[i]
            val leg = hypot((b.north - a.north).toDouble(), (b.east - a.east).toDouble())
            val steps = maxOf(1, kotlin.math.ceil(leg / 0.125).toInt())
            for (s in 1..steps) {
                val tt = s / steps.toFloat()
                out.add(RoutePoint(a.north + tt * (b.north - a.north), a.east + tt * (b.east - a.east), a.down + tt * (b.down - a.down)))
            }
        }
        return out
    }
}
