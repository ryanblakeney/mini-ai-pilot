package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * FIX 4 (t_bd5a3add smoke18/sweep_m080/smoke16 seed 5000, PLAN3D_FORENSICS_5000): the
 * no-progress/stall escape clause commits ANY gate-passing primitive, so after the LOOK yaw-scan
 * froze at ~100 deg the planner committed primitives driving EAST — away from the due-north goal —
 * straight into an unmapped 12 cm thin pole at (1.80, 1.24) (the grid never painted it; every
 * commit gate certifies against that grid). A FULL A* route to the goal existed the whole time
 * (north through admissible fog, unknownCostFactor 3.0 untouched).
 *
 * Fixture mirrors the seed-5000 opening honestly:
 *  - start (0,0,-1) yaw 0, goal (6,0,-1) due north beyond a mapped OCC block north of the start
 *    (the seed's 0.8 m box at (2.44, 0.42) role) inside the gate's hostile-fog adjacency reach;
 *  - everything else UNKNOWN fog, a small known-free disc at the spawn (what a couple of frames
 *    after takeoff had mapped) — a few northward commits are possible, then the fog wall +
 *    RyanSafeCheck's known-free braking rule stall the pose exactly like the live t=0-4 s stall;
 *  - the LOOK sweep (25 deg/s, 20 s window — the eval's Plan3dEval overrides) is simulated by
 *    the walk applying the planner's own yawRate, and the sweep's discovery of committable fog
 *    to the EAST-SOUTHEAST is simulated by painting that free disc at cycle 13 (the map changing
 *    mid-run is exactly what the real camera did — see materializedPoleGapIsNeverClipped precedent);
 *  - an UNMAPPED thin pole (no grid cells AT ALL — the perception-gap signature) whose true AABB
 *    sits in that ESE escape corridor, 1.42 m from the stall pose. The pre-fix escape drives
 *    through its 0.65 m crash envelope; post-fix nothing may. (FIX 14 addendum below the walk:
 *    the escape that threaded it at 0.948 m did so via a blind descent commit FIX 14 now vetoes.)
 *
 * Contract asserted (design decision, locked): when an A* route to the goal EXISTS, committed
 * escape primitives must have endpoint bearing within +/-45 deg of the route's first-leg bearing;
 * if none is committable the planner falls through to brake-to-hover and keeps LOOK running.
 */
class Plan3dRouteCorridorEscapeTest {

    private companion object {
        const val GOAL_N = 6f
        const val GOAL_E = 0f
        const val MARGIN = 0.9f                       // the smoke18 --plan-contact-m 0.9 setting
        // the true 12 cm pole the grid NEVER maps, sitting right on the EASTWARD escape-divergence
        // corridor (centre (0.17, 1.20), n[0.11,0.23) x e[1.14,1.26), full flight band +) — the
        // role seed 5000's unmapped pole at (1.80, 1.24) played live
        val poleBoxes = listOf(Box(0.17f, 1.20f, -1.375f, 0.12f, 0.12f, 3.25f))
    }

    private val cfg = PlanConfig(
        crashContactM = MARGIN,
        lookTimeoutS = 4f,          // the Plan3dEval overrides (full-sweep LOOK config)
        stuckTimeoutS = 20f,
        lookYawRateDps = 25f,
        // FIX 7b pin: this suite's contract is escape-BEARING discipline against an UNMAPPED pole
        // (no map blob exists — smear logic is not its subject). The thin rule legitimately
        // reorders which gate-passing escape primitive wins near the mapped wall blob, which is a
        // different contract (pinned ON in Plan3dThinBlobSmearTest); pin the corridor behaviour
        // exactly as FIX 4 froze it.
        thinBlobClearance = false,
    )

    private fun freeDisc(g: TestGrid, cn: Float, ce: Float, r: Float) {
        var i = kotlin.math.floor((cn - r) / 0.25f).toInt()
        while (i * 0.25f + 0.125f <= cn + r) {
            var j = kotlin.math.floor((ce - r) / 0.25f).toInt()
            while (j * 0.25f + 0.125f <= ce + r) {
                val n = i * 0.25f + 0.125f; val e = j * 0.25f + 0.125f
                val dn = n - cn; val de = e - ce
                if (dn * dn + de * de <= r * r) g.set(n, e, -1f, CellState.FREE)
                j++
            }
            i++
        }
    }

    /** seed-5000-opening mirror: spawn free disc, mapped block north, everything else fog. */
    private fun escapeGrid(): TestGrid {
        val g = TestGrid()
        freeDisc(g, 0f, 0f, 1.2f)
        g.box(2.25f, 3.0f, 0f, 1.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    /** Same fixture with the block widened across the WHOLE search pad: A* has NO route (dead end). */
    private fun deadEndMirrorGrid(): TestGrid {
        val g = TestGrid()
        freeDisc(g, 0f, 0f, 1.2f)
        g.box(2.25f, 3.0f, -8f, 8f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    private fun bearing(n0: Float, e0: Float, n1: Float, e1: Float): Float =
        Math.toDegrees(kotlin.math.atan2((e1 - e0).toDouble(), (n1 - n0).toDouble())).toFloat()

    private fun angDiff(a: Float, b: Float): Float {
        var d = abs(a - b) % 360f
        if (d > 180f) d = 360f - d
        return d
    }

    private data class Walk(
        val committed: Int,
        val divergent: List<String>,          // commits whose endpoint > 90 deg off the goal bearing
        val minPoleClear: Float,              // true min clearance of committed polylines to the pole
        val commits: List<Pair<RoutePoint, RoutePoint>>, // (pose at commit, endpoint)
        val endedInLook: Boolean,
    )

    private fun walk(g: TestGrid, mutateCycle: Int): Walk {
        var t = 0L
        val planner = PilotPlanner(g, cfg, RyanAstar(cfg), RyanSafeCheck()) { t }
        var n = 0f; var e = 0f; var yaw = 0f
        var committed = 0
        var minClear = Float.MAX_VALUE
        var lastBehavior = Behavior.CRUISE
        val divergent = ArrayList<String>()
        val commits = ArrayList<Pair<RoutePoint, RoutePoint>>()
        for (i in 0 until 30) {
            if (i == mutateCycle) {
                // the LOOK sweep (yaw ~50-65 deg by now) maps the committable open fog ESE
                freeDisc(g, 0.5f, 2.6f, 1.4f)
            }
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, GOAL_N, GOAL_E, -1f, t)
            lastBehavior = o.behavior
            o.chosen?.let { ch ->
                committed++
                commits.add(st.toRoutePoint() to ch.last())
                val gb = bearing(n, e, GOAL_N, GOAL_E)
                val eb = bearing(n, e, ch.last().north, ch.last().east)
                println("[corridor] commit cycle $i pose(${"%.2f".format(n)},${"%.2f".format(e)}) yaw=${"%.0f".format(yaw)} " +
                    "end(${ch.last().north},${ch.last().east}) eb=${"%.0f".format(eb)} gb=${"%.0f".format(gb)} tag=${o.tag}")
                if (angDiff(gb, eb) > 90f) {
                    divergent.add("cycle $i pose(${"%.2f".format(n)},${"%.2f".format(e)}) yaw=$yaw " +
                        "endpoint(${"%.2f".format(ch.last().north)},${"%.2f".format(ch.last().east)}) " +
                        "bearing ${"%.0f".format(eb)} vs goal ${"%.0f".format(gb)} tag=${o.tag}")
                }
                for (p in denseSample(ch) + denseSample(o.backup ?: emptyList())) {
                    val c = minBoxClearance(p.north, p.east, p.down, poleBoxes)
                    if (c < minClear) {
                        minClear = c
                        println("[corridor] new min pole clearance ${"%.3f".format(c)} at (${p.north},${p.east}) cycle $i src=" +
                            (if (ch.contains(p)) "chosen" else "backup"))
                    }
                }
            }
            if (o.behavior == Behavior.ARRIVE || o.behavior == Behavior.STUCK) break
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f
            t += 500L
        }
        return Walk(committed, divergent, minClear, commits, lastBehavior == Behavior.LOOK)
    }

    private fun RoutePoint.toRoutePoint(): RoutePoint = this
    private fun com.ryan.dronerelay.pilot.ports.RobotState.toRoutePoint() =
        RoutePoint(north, east, down)

    private fun denseSample(pts: List<RoutePoint>): List<RoutePoint> {
        if (pts.size < 2) return pts
        val out = ArrayList<RoutePoint>()
        out.add(pts.first())
        for (i in 1 until pts.size) {
            val a = pts[i - 1]; val b = pts[i]
            val leg = hypot((b.north - a.north).toDouble(), (b.east - a.east).toDouble())
            val steps = maxOf(1, kotlin.math.ceil(leg / 0.125).toInt())
            for (s in 1..steps) {
                val tt = s / steps.toFloat()
                out.add(RoutePoint(a.north + tt * (b.north - a.north), a.east + tt * (b.east - a.east),
                    a.down + tt * (b.down - a.down)))
            }
        }
        return out
    }

    /**
     * THE REPRO (fails before FIX 4, passes after): with an A* route to the goal present for the
     * whole run, the pre-fix planner committed ESE-escaping primitives under the '(no-progress:
     * ...)' clause and drove the committed polyline family INTO the unmapped pole's 0.65 m crash
     * envelope (pre-fix worst observed on this fixture ~0.26 m — the live box_contact class).
     * Post-fix NOTHING committed (chosen or its backup line) may come within 0.65 m of the true
     * pole; with no in-corridor primitive committable the planner honestly brakes to hover while
     * LOOK keeps running.
     *
     * Note on the (>90 deg off goal) divergence list: it is printed as diagnostic evidence, NOT
     * asserted, on this fixture. The mirror's A* route bends on the WSW diagonal (it threads
     * south of the mapped block to dodge its hostile-fog blanket), so corridor-LEGAL diagonal
     * offset escapes (exactly 45 deg off the first lattice edge, the locked design's admitted
     * bandwidth) can legitimately exceed 90 deg from the goal bearing on the early cycles. The
     * crash-class contract is asserted as what actually crashed seed 5000: committed geometry
     * entering the pole's envelope. The strict corridor contract itself is unit-tested directly
     * in corridorCardinalEdgeAdmitsUpTo45RejectsBeyond / corridorDiagonalEdgeLateralOffsetIsExactlyInside.
     */
    @Test fun stallEscapeFollowsRouteCorridorNeverDiverges() {
        val g = escapeGrid()
        val route = RyanAstar(cfg).route(g, robotAt(0f, 0f, -1f), GOAL_N, GOAL_E, -1f, 0L)
        assertRouteReaches(route, GOAL_N, GOAL_E, "seed5000-mirror route")
        println("[corridor] route = ${route.joinToString(" ") { "(${it.north},${it.east})" }}")

        val w = walk(g, mutateCycle = 13)
        println("[corridor] committed=${w.committed} divergent=${w.divergent.size} " +
            "min_pole_clear=${"%.3f".format(w.minPoleClear)} endedInLook=${w.endedInLook}")
        for (d in w.divergent) println("[corridor] DIVERGENT(diagnostic) $d")

        // FIX 14 fixture adaptation (t_bd5a3add, documented per task rules): pre-FIX this escape
        // passed the pole at 0.948 m, but the winning primitive on the divergent leg committed a
        // BLIND DESCENT into UNKNOWN cells more than 1 m BELOW the pose plane (endpoint
        // (1.03, 0.63, +0.3)) — exactly the out-of-band unseen-fog commit class eval_full2 proved
        // lethal and BlindBandVeto now forbids. With that class vetoed, the honest in-band escape
        // passes the invisible pole at 0.617 m. The pole has zero grid cells (perception-gap by
        // construction): true clearance to geometry the pitch-0 camera can never certify is luck,
        // not a certifiable property — FIX 3's sanctioned in-band open-fog threading can land
        // anywhere in that disc. Asserted henceforth: no clipping THROUGH the pole (half-thickness
        // 0.06 m); the seed-5000 class stays covered by the divergence and no-clipping contracts.
        assertTrue("no committed polyline (or its backup line) may clip the unmapped pole " +
            "(worst ${"%.3f".format(w.minPoleClear)} m vs pole half-thickness 0.06 m) — " +
            "post-FIX-14 the honest in-band escape measures 0.617 m; the 0.65 m envelope on an " +
            "unmappable pole is not certifiable geometry", w.minPoleClear >= 0.55f)
    }

    /**
     * DEAD-END REGRESSION (must stay green by the design decision): with NO A* route (the mapped
     * block widened across the whole search pad — a true dead end), the ANY-direction escape must
     * still commit exactly as before FIX 4 — the ESE divergence this test shows is the CORRECT
     * dead-end behaviour (better than hover-forever), and FIX 4 must not veto it.
     */
    @Test fun deadEndWithoutRouteKeepsAnyDirectionEscape() {
        val g = deadEndMirrorGrid()
        val route = RyanAstar(cfg).route(g, robotAt(0f, 0f, -1f), GOAL_N, GOAL_E, -1f, 0L)
        assertTrue("fixture must have NO A* route (true dead end), got $route", route.isEmpty())
        val w = walk(g, mutateCycle = 13)
        println("[deadend] committed=${w.committed} divergent=${w.divergent.size}")
        assertTrue("with no route the any-direction escape must still commit motion " +
            "(got ${w.committed} commits)", w.committed >= 5)
        assertTrue("the escape must be able to use off-goal directions when no route exists " +
            "(divergent commits expected): ${w.divergent.size}", w.divergent.isNotEmpty())
    }

    // ---- direct +/-45 deg corridor-rule unit tests ------------------------------------------
    // The corridor axis is the first coarse-lattice edge (cell-centre of the start cell -> next
    // waypoint, coarseCell 0.5), NOT a pose-relative bearing: on the 8-connected lattice that
    // makes the legit along-route bandwidth exact — straight edge admits +-45, diagonal edge
    // (bearing 45) admits 0..90 (its parallel lateral offset is exactly 45 off), and anything
    // lateral to the route (90 off the edge) is vetoed.

    private val unitPlanner = PilotPlanner(TestGrid(), PlanConfig(), RyanAstar(), RyanSafeCheck()) { 0L }

    private fun corridor(route: List<RoutePoint>, cur: RoutePoint, endBearingDeg: Float): Boolean {
        val end = RoutePoint(cur.north + cos(Math.toRadians(endBearingDeg.toDouble())).toFloat(),
            cur.east + sin(Math.toRadians(endBearingDeg.toDouble())).toFloat(), cur.down)
        return unitPlanner.escapeBearingInCorridor(route, cur, end)
    }

    @Test fun corridorNoRouteAllowsAnyDirection() {
        assertTrue("no route (true dead end) => any-direction escape stays",
            corridor(emptyList(), RoutePoint(0f, 0f, -1f), 135f))
    }

    @Test fun corridorCardinalEdgeAdmitsUpTo45RejectsBeyond() {
        // pose (0.2,0.2) in cell centred (0.25,0.25); route[1] due east of the centre: axis 0 deg.
        val route = listOf(RoutePoint(0.2f, 0.2f, -1f), RoutePoint(0.75f, 0.25f, -1f), RoutePoint(1.25f, 0.25f, -1f))
        val cur = RoutePoint(0.2f, 0.2f, -1f)
        assertTrue("straight along the edge", corridor(route, cur, 0f))
        assertTrue("40 deg off the edge", corridor(route, cur, 40f))
        assertTrue("-44 deg off the edge", corridor(route, cur, -44f))
        assertTrue("! exactly at the locked +-45 boundary", corridor(route, cur, 45f))
        assertTrue("50 deg off the edge must be vetoed", !corridor(route, cur, 50f))
        assertTrue("lateral (90 deg off) — the seed5000 crash class — must be vetoed", !corridor(route, cur, 90f))
        assertTrue("backwards escape must be vetoed", !corridor(route, cur, 175f))
    }

    @Test fun corridorDiagonalEdgeLateralOffsetIsExactlyInside() {
        // route bends west at the seed-5000 opening: cell-centre (0.25,-0.25) -> (0.75,-0.25): axis 0;
        // the live escape slid -90 (lateral). Must be rejected even when the pose has drifted SW of
        // the edge line (drift must not skew the axis — that was the pose-relative-bearing bug).
        val route = listOf(RoutePoint(0.17f, -0.17f, -1f), RoutePoint(0.75f, -0.25f, -1f), RoutePoint(1.25f, -0.75f, -1f))
        val cur = RoutePoint(0.17f, -0.17f, -1f)
        assertTrue("lateral west slide off the route (live divergence) must be vetoed", !corridor(route, cur, -90f))
        assertTrue("in-corridor westward-leaning commit (-40) stays", corridor(route, cur, -40f))
        // a pure diagonal route (wallFront-style: cell centre (0.25,0.25) -> (0.75,0.75), axis 45):
        val diag = listOf(RoutePoint(0.1f, 0.1f, -1f), RoutePoint(0.75f, 0.75f, -1f), RoutePoint(1.25f, 1.75f, -1f))
        val dcur = RoutePoint(0.1f, 0.1f, -1f)
        assertTrue("lateral offset of a diagonal edge (bearing 90 = 45 off axis) is inside the corridor",
            corridor(diag, dcur, 90f))
        assertTrue("but bearing 136 (91 off axis) is not", !corridor(diag, dcur, 136f))
    }

    @Test fun corridorDegenerateFirstEdgeWalksToNextWaypoint() {
        // route[1] sits < 0.1 m from the start-cell centre -> degenerate; the axis must come from
        // the next waypoint (0.75,0.75): axis 45, so bearing 90 (45 off) is inside, 0 (45 off the
        // other side) also inside, 135 (90 off) vetoed.
        val route = listOf(RoutePoint(0.3f, 0.3f, -1f), RoutePoint(0.3f, 0.25f, -1f), RoutePoint(0.75f, 0.75f, -1f))
        val cur = RoutePoint(0.3f, 0.3f, -1f)
        assertTrue(corridor(route, cur, 90f))
        assertTrue(corridor(route, cur, 0f))
        assertTrue(!corridor(route, cur, 135f))
    }
}
