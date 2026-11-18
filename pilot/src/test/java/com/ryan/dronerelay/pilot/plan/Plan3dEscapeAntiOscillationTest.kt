package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.ports.RobotState
import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 8 (t_bd5a3add smoke23 seed5000/5001, PLAN-3D round 8): bounded anti-oscillation guard on
 * no-progress escape commits — an escape commit followed within ESCAPE_REVERSE_GUARD_S (1.0 s) by
 * an OPPOSITE escape (> 90 deg apart in world endpoint bearing) is refused unless it strictly
 * improves the goal distance below the previous escape's endpoint AND does not retrace inside
 * ESCAPE_RETRACE_M of that escape's start. Route EMPTY (dead-end escapes) and progressed commits
 * are never guarded (FIX 4 corridor carve-out parity keeps those fixtures byte-identical).
 *
 * OFFLINE FORENSICS (honest scope statement, see commit message): the smoke23 fpvlog stream was
 * replayed (Plan3dSpawnReplayProbeTest) and does NOT contain a single escape pair meeting the
 * guard's rejection criteria (0 opposite-bearing no-progress commits within 1.0 s on BOTH seeds;
 * the live escape bearings were 16.4s:81, 16.6s:87, 21.3s:-172, 22.9s:-49, 23.4s:-57, 23.8s:-57,
 * 24.0s:-71, 24.4s:-63 — same-side clusters, not a seesaw). The live freeze measured 123/135
 * freeze-window ticks at brake-to-hover (2 cm total path; net (0.01,-0.01)); the dominant commit
 * starvations in the offline replay were the known-free slice gate (~83/tick rejFree) and the
 * collide prefilter (~17/tick), with FIX 7b thin inflation worsening commits by ~30% (A/B: 11 vs
 * 17 commits over 60 s). So this guard is pinned as BOUNDED INSURANCE against body-frame escape
 * flip-flops during the LOOK yaw-scan (the primitive#4->#1->#64 spec churn the tag stream shows),
 * NOT claimed as the fix for the measured spawn freeze — the evidence says the freeze is a
 * map-coverage / known-free-gate starvation at the painted-free rim, an actuation-response gap on
 * sub-0.35 m/s twin commands, and the altitude sag that FIX 9 addresses. Refuted hypotheses (kept
 * on record per task instruction "pick the fix your repro proves"): (a) thin inflation blocking
 * the A* START cell — route existed at spawn on both seeds (19 points); (b) pose inside the thin
 * envelope — measured spawn clearance kept the pose outside every envelope.
 */
class Plan3dEscapeAntiOscillationTest {

    private val cfg = PlanConfig()
    private val goal = RoutePoint(6f, 0f, -1f)

    /** Planner whose [PilotPlanner.route] is populated: open fog grid, A* always finds the fog route. */
    private fun plannerWithRoute(): PilotPlanner {
        var t = 0L
        val p = PilotPlanner(TestGrid(), cfg, RyanAstar(cfg), RyanSafeCheck()) { t }
        p.planDetailed(RobotState(0L, 0f, 0f, -1f, 0f, 0f, 0f, 0f), 6f, 0f, -1f, 0L)
        return p
    }

    /** Dead-end mirror: a wall across the whole search pad (Plan3dRouteCorridorEscapeTest idiom). */
    private fun deadEndPlanner(): PilotPlanner {
        val g = TestGrid()
        g.box(-2f, 30f, -20f, 20f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        var t = 0L
        val p = PilotPlanner(g, cfg, RyanAstar(cfg), RyanSafeCheck()) { t }
        p.planDetailed(RobotState(0L, 0f, 0f, -1f, 0f, 0f, 0f, 0f), 6f, 0f, -1f, 0L)
        return p
    }

    private fun seed(p: PilotPlanner, start: RoutePoint, brgDeg: Double, endGoalM: Float, ms: Long) {
        p.lastEscapeStart = start
        p.lastEscapeBrgDeg = brgDeg
        p.lastEscapeEndGoalM = endGoalM
        p.lastEscapeMs = ms
    }

    @Test fun guardPassesWithNoHistory() {
        val p = plannerWithRoute()
        assertTrue(p.route.isNotEmpty())
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 5_000L))
    }

    @Test fun oppositeEscapeInsideWindowWithoutImprovementIsRejected() {
        val p = plannerWithRoute()
        // last escape went NORTH (brg 0), ended 5.0 m from goal, committed 500 ms ago
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 5.0f, 1_000L)
        // candidate flees SOUTH from (0,0) to (-1,0): bearing 180 (> 90 apart), ends 7.0 m from
        // goal — no strict improvement over the previous escape's endpoint -> REJECT
        assertFalse(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 1_500L))
    }

    @Test fun sameSideEscapeInsideWindowPasses() {
        val p = plannerWithRoute()
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 5.0f, 1_000L)
        // NE escape (bearing ~86) is well within 90 deg of north -> allowed
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(1f, 0.1f, -1f), goal, 1_500L))
    }

    @Test fun oppositeEscapeWithStrictGoalImprovementPasses() {
        val p = plannerWithRoute()
        // previous escape ended 8.0 m from goal; south candidate ends 7.0 m -> strict improvement
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 8.0f, 1_000L)
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 1_500L))
    }

    @Test fun strictImprovementThatRetracesPreviousEscapeIsStillRejected() {
        val p = plannerWithRoute()
        // previous escape STARTED at (-0.9, 0.05); the "improving" south escape lands (-1,0)
        // — 0.11 m back inside the retrace floor of that start -> retrace, REJECT
        seed(p, RoutePoint(-0.9f, 0.05f, -1f), 0.0, 8.0f, 1_000L)
        assertFalse(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 1_500L))
    }

    @Test fun guardExpiresAfterTheWindow() {
        val p = plannerWithRoute()
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 5.0f, 1_000L)
        // 1.2 s later: window (1.0 s) expired, the same opposite escape is allowed again
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 2_200L))
    }

    @Test fun deadEndEmptyRouteEscapesAreNeverGuarded() {
        val p = deadEndPlanner()
        assertTrue(p.route.isEmpty())
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 5.0f, 1_000L)
        // opposite escape inside the window on a DEAD END must still pass (FIX 4 ANY-direction parity)
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(-1f, 0f, -1f), goal, 1_500L))
    }

    @Test fun degenerateZeroMoveHasNoBearingToCondemn() {
        val p = plannerWithRoute()
        seed(p, RoutePoint(0f, 0f, -1f), 0.0, 5.0f, 1_000L)
        assertTrue(p.escapeAntiOscillationOk(RoutePoint(0f, 0f, -1f), RoutePoint(0f, 0f, -1f), goal, 1_200L))
    }
}
