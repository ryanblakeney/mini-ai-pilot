package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.max

/**
 * FIX 14 (t_bd5a3add, eval_full2 GT_VIOLATION / stuck class): the BLIND-BAND veto.
 *
 * Evidence (locked diagnosis, eval_full2/seedNNNN): committed polylines passed <= 0.65 m of TRUE
 * obstacles at AGL 6-6.9 while the spawn/hold altitude was 4.7 m (block tops 5.0/5.9, thin 0.12 m
 * poles up to 7.2 m). The pitch-0 camera provably never sees beyond ~0.43 x horizontal distance
 * above/below its plane — everything beyond ±0.75 m vertical of the pose that still reads UNKNOWN
 * is blind fog, and A*'s 3x-cost fog passability routed over the mapped block tops straight into
 * it (measured true clearances down to -0.028 m). The rule (see BlindBandVeto): the chosen full
 * polyline AND the backup braking line may commit no sampled point that is UNKNOWN AND more than
 * BAND_HALF_M (0.75 m) vertically from the CURRENT pose. In-band points keep every pre-existing
 * rule unchanged; beyond-band points the sensor actually saw (FREE) stay legal — the rule is about
 * UNSEEN FOG, not altitude.
 *
 * Fixture convention (FixtureGrids): down is DOWN-positive, pose plane down = -1, so "up" is more
 * negative down. All fixtures below build the task's canonical scene: a wall whose top sits 1.5 m
 * ABOVE the pose plane (beyond the band), everything above the top UNKNOWN — the ONLY way across
 * is up, over the top, through blind fog: the eval_full2 crash lane.
 */
class BlindBandVetoTest {

    private val margin = 0.65f                       // twin DRONE_CONTACT_M (the live eval setting)
    private val envCfg = PlanConfig(crashContactM = margin)
    // thin-blob smear clearance is orthogonal to the band rule and would dominate the tight corridor
    // fixtures; these tests isolate FIX 14.
    private val envCfgNoThin = PlanConfig(crashContactM = margin, thinBlobClearance = false)
    private val preFixCfg = PlanConfig(crashContactM = margin, thinBlobClearance = false, blindBandVeto = false)
    private val poseD = -1f

    /**
     * 3 m-wide corridor along north with a forward wall at north [1.6,1.85) whose TOP is down
     * -2.5 = 1.5 m ABOVE the pose plane; everything above the top is UNKNOWN (unpainted) — the
     * gap is ONLY reachable by going up over the top through blind fog. [withGap] punches a
     * 1.5 x 1.5 in-band hole (down [-1.75,-0.25) x east [-0.75,0.75), stored-FREE wins) that the
     * existing rules thread at 0.65 unchanged.
     */
    private fun corridorUpGap(withGap: Boolean): TestGrid {
        val g = TestGrid()
        g.box(-1f, 6f, -1.5f, 1.5f, 0f, 0.25f, CellState.FREE)        // corridor floor slab
        g.box(-1f, 6f, -1.5f, 1.5f, -1.5f, -0.5f, CellState.FREE)     // flight band (pose plane)
        g.box(-1f, 6f, -1.75f, -1.5f, -2.5f, 0.25f, CellState.OCCUPIED) // side wall W
        g.box(-1f, 6f, 1.5f, 1.75f, -2.5f, 0.25f, CellState.OCCUPIED)   // side wall E
        g.box(1.6f, 1.85f, -1.75f, 1.75f, -2.5f, 0.25f, CellState.OCCUPIED) // forward wall, top 1.5 above pose
        if (withGap) g.box(1.6f, 1.85f, -0.75f, 0.75f, -1.75f, -0.25f, CellState.FREE)
        return g
    }

    /** Points of [pts] that are UNKNOWN further than the band from [fromDown] (the invariant). */
    private fun blindViolations(pts: List<RoutePoint>, g: TestGrid, fromDown: Float): List<RoutePoint> =
        pts.filter { abs(it.down - fromDown) > BlindBandVeto.BAND_HALF_M + 1e-3f &&
            g.query(it.north, it.east, it.down, 0L) == CellState.UNKNOWN }

    private class Walk {
        var arrived = false; var sawStuck = false; var committed = 0
        var blindCommits = 0; var rejBandTotal = 0; var maxChosenNorth = -999f
        var maxChosenUp = 0f
    }

    /** Drives the planner over the corridor scene at the live 5 Hz, integrating the command (incl. vertical). */
    private fun driveWalk(g: TestGrid, cfg: PlanConfig, cycles: Int, goalN: Float, goalD: Float): Walk {
        var t = 0L; var n = 0f; var e = 0f; var d = poseD; var yaw = 0f
        val planner = PilotPlanner(g, cfg, RyanAstar(cfg), RyanSafeCheck()) { t }
        val w = Walk()
        var i = 0
        while (i < cycles) {
            i++
            val st = robotAt(n, e, d).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, goalN, 0f, goalD, t)
            w.rejBandTotal += planner.rejBand
            val pts = (o.chosen ?: emptyList()) + (o.backup ?: emptyList())
            if (o.chosen != null) {
                w.committed++
                if (blindViolations(pts, g, st.down).isNotEmpty()) w.blindCommits++
                for (p in pts) w.maxChosenNorth = max(w.maxChosenNorth, p.north)
                for (p in o.chosen!!) w.maxChosenUp = max(w.maxChosenUp, abs(p.down - st.down))
            }
            if (o.behavior == Behavior.ARRIVE) { w.arrived = true; break }
            if (o.behavior == Behavior.STUCK) w.sawStuck = true
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; d += o.cmd.down * 0.5f
            yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f; if (yaw < 0f) yaw += 360f
            t += 500L
        }
        return w
    }

    // ---- 1) gate semantics: over-gap climb through blind fog is vetoed, in-band passes ----

    @Test fun unknownBeyondBandVetoesOverGapCommit() {
        val g = corridorUpGap(withGap = false)
        // the over-gap climb: cross the wall top at down -3.2 (2.2 m above the pose plane), all UNKNOWN
        val overGap = listOf(
            RoutePoint(0f, 0f, -1f), RoutePoint(1.0f, 0f, -1.5f), RoutePoint(1.7f, 0f, -2.4f),
            RoutePoint(2.5f, 0f, -3.2f), RoutePoint(3.5f, 0f, -3.2f), RoutePoint(4.5f, 0f, -2.4f),
        )
        assertFalse("a chosen polyline crossing the wall top through UNKNOWN fog beyond ±0.75 m " +
            "of the pose altitude must be vetoed (the eval_full2 crash lane)",
            BlindBandVeto.polylineBlindFree(g, overGap, poseD, 0L))
        // an in-band polyline (max 0.6 m above the plane, still UNKNOWN fog above the painted band)
        val inBand = listOf(RoutePoint(0f, 0f, -1f), RoutePoint(1.0f, 0f, -1.6f), RoutePoint(2.5f, 0f, -1.6f))
        assertTrue("in-band UNKNOWN points stay legal under every pre-existing rule",
            BlindBandVeto.polylineBlindFree(g, inBand, poseD, 0L))
    }

    @Test fun paintedFreeAboveWallTopLegalizesOverGap() {
        val g = corridorUpGap(withGap = false)
        val overGap = listOf(RoutePoint(1.7f, 0f, -2.4f), RoutePoint(2.5f, 0f, -3.2f), RoutePoint(3.5f, 0f, -3.2f))
        assertFalse("control: UNKNOWN above the top vetoes", BlindBandVeto.polylineBlindFree(g, overGap, poseD, 0L))
        // the same volume PAINTED FREE = the camera actually saw it -> altitude alone is legal
        g.box(1.6f, 4.5f, -1.5f, 1.5f, -3.5f, -2.5f, CellState.FREE)
        assertTrue("seen-FREE beyond the band is legal — the rule is about UNSEEN fog, not altitude",
            BlindBandVeto.polylineBlindFree(g, overGap, poseD, 0L))
        // and a beyond-band point still outside the seen volume keeps the veto (proof is per-cell)
        g.set(5.25f, 0f, -3.2f, CellState.UNKNOWN)
        assertFalse(BlindBandVeto.polylineBlindFree(g, listOf(RoutePoint(5.25f, 0f, -3.2f)), poseD, 0L))
    }

    @Test fun backupBrakingLineOnlyViolationVetoes() {
        val g = corridorUpGap(withGap = false)
        // motion polyline fully in-band (UNKNOWN but legal); a braking line sampled from a
        // commit point beyond the band (drone already above its band, same 0.9 m offset the
        // gate checks for the backup arm) violates on its own — mirror of the FIX D1
        // backup-leak class: both polylines are checked independently.
        val motion = listOf(RoutePoint(0f, 0f, -1.6f), RoutePoint(0.8f, 0f, -1.6f))   // UNKNOWN, in-band
        val brake = listOf(RoutePoint(0.4f, 0f, -1.9f), RoutePoint(0.8f, 0f, -1.9f), RoutePoint(1.2f, 0f, -1.9f))
        assertTrue(BlindBandVeto.polylineBlindFree(g, motion, poseD, 0L))
        assertFalse("a braking-line-only blind-fog violation must veto the candidate too",
            BlindBandVeto.polylineBlindFree(g, brake, poseD, 0L))
    }

    // ---- 2) route side: band fog impassable, goal clamp, 2D untouched ----

    @Test fun bandViewReportsBlindFogAsBlocked() {
        val g = FixtureGrids.freeRoom()
        val view = BlindBandGrid(g, poseD)
        assertEquals(CellState.FREE, view.query(0f, 0f, poseD, 0L))                  // in-band pass-through
        assertEquals(CellState.UNKNOWN, view.query(0f, 0f, -1.6f, 0L))                // in-band fog stays fog
        assertEquals(CellState.OCCUPIED, view.query(0f, 0f, -3.0f, 0L))               // UNKNOWN beyond band -> blocked
        assertEquals(CellState.OCCUPIED, view.query(0f, 0f, -0.2f, 0L))               // below band likewise
        g.set(0f, 0f, -3.0f, CellState.FREE)
        assertEquals(CellState.FREE, view.query(0f, 0f, -3.0f, 0L))                   // seen-FREE passes through
        assertEquals(g.occupiedCount(0L), view.occupiedCount(0L))                     // raw store untouched
    }

    @Test fun routeNeverEndsInBlindFogBeyondBand() {
        val g = FixtureGrids.freeRoom()   // goal cell 1.6 m above the pose plane reads UNKNOWN
        val goalDUp = poseD - 1.6f
        var t = 0L
        val on = PilotPlanner(g, envCfg, RyanAstar(envCfg), RyanSafeCheck()) { t }
        on.planDetailed(robotAt(0f, 0f, poseD), 6f, 0f, goalDUp, 0L)
        assertTrue("FIX 14 on: a route must still exist (goal clamp keeps it in-band)", on.route.isNotEmpty())
        val offenders = on.route.filter { abs(it.down - poseD) > BlindBandVeto.BAND_HALF_M + 1e-3f &&
            g.query(it.north, it.east, it.down, 0L) == CellState.UNKNOWN }
        assertTrue("the found route may contain no UNKNOWN point beyond ±0.75 m of the start altitude: " +
            "$offenders", offenders.isEmpty())
        assertEquals(6f, on.route.last().north, 1e-3f)   // horizontal progress to the goal column intact
        // non-vacuity control: OFF, the un-clamped goal point IS an out-of-band UNKNOWN point (the hole)
        var t2 = 0L
        val off = PilotPlanner(g, preFixCfg.copy(thinBlobClearance = true), RyanAstar(preFixCfg), RyanSafeCheck()) { t2 }
        off.planDetailed(robotAt(0f, 0f, poseD), 6f, 0f, goalDUp, 0L)
        assertTrue("control (blind band OFF): the route DOES end on an out-of-band UNKNOWN goal — " +
            "exactly the carrot-into-fog hole FIX 14 closes",
            blindViolations(off.route, g, poseD).isNotEmpty())
    }

    @Test fun twoDimensionalRoutesAreUnaffected() {
        // classic 2D wall-with-gap: same-altitude goal, in-band gap — the route must be IDENTICAL
        // with FIX 14 on (byte-identical frozen guarantee for every 2D fixture).
        val g = FixtureGrids.wallWithGap()
        var t = 0L
        val on = PilotPlanner(g, envCfg, RyanAstar(envCfg), RyanSafeCheck()) { t }
        on.planDetailed(robotAt(0f, 0f, poseD), 6f, 1.75f, poseD, 0L)
        var t2 = 0L
        val off = PilotPlanner(g, envCfg.copy(blindBandVeto = false), RyanAstar(envCfg), RyanSafeCheck()) { t2 }
        off.planDetailed(robotAt(0f, 0f, poseD), 6f, 1.75f, poseD, 0L)
        assertEquals(on.route, off.route)
        assertRouteReaches(on.route, 6f, 1.75f, "2D wallWithGap with FIX 14 on")
    }

    // ---- 3) planner end-to-end drive walks (validated scene, see climbScene below) ----

    /**
     * The validated end-to-end scene. 3.5 m corridor (> the BlobEnvelope closing slot of 2.0 m,
     * so the corridor centre stays committable), side pockets painted FREE from just above the
     * pose band: the pitch-0 camera evidence then scores CLIMB candidates above flat ones exactly
     * as in eval_full2 (their lateral probes reach seen space up top), while every point they
     * gain above the lane band is UNKNOWN. The forward wall (variant SOLID/GAP) spans +-12 m —
     * wider than A*'s padded search box, so the carrot is never bent around it. FREE: no forward
     * wall and the whole column above the lane painted FREE (everything the climb crosses was
     * seen) — the altitude-alone control.
     */
    private fun climbScene(variant: String): TestGrid {
        val g = TestGrid()
        g.box(-1f, 10f, -0.5f, 0.5f, -1.5f, -0.5f, CellState.FREE)           // seen lane band
        g.box(-1f, 10f, 0.25f, 1.75f, -2.75f, -1.5f, CellState.FREE)         // tall-gap pockets the
        g.box(-1f, 10f, -1.75f, -0.25f, -2.75f, -1.5f, CellState.FREE)       // camera can see above
        g.box(-1f, 10f, 1.75f, 2.0f, -3.5f, 0.25f, CellState.OCCUPIED)       // side walls
        g.box(-1f, 10f, -2.0f, -1.75f, -3.5f, 0.25f, CellState.OCCUPIED)
        if (variant == "FREE") {
            g.box(-1f, 10f, -0.5f, 0.5f, -5.5f, -1.5f, CellState.FREE)       // above fully seen
        } else {
            g.box(4.0f, 4.25f, -12.0f, 12.0f, -3.5f, 0.25f, CellState.OCCUPIED) // forward wall
            if (variant == "GAP") g.box(4.0f, 4.25f, -1.5f, 1.5f, -2.85f, -0.15f, CellState.FREE)
        }
        return g
    }

    @Test fun plannerVetoesOverGapClimbAndStallsHonestly() {
        val g = climbScene("SOLID")
        val w = driveWalk(g, envCfgNoThin, cycles = 60, goalN = 8f, goalD = poseD)
        assertTrue("the blind-band veto must actually fire at the gate (climb candidates into " +
            "blind fog reach the battery as top-scored survivors)", w.rejBandTotal > 0)
        assertEquals("FIX 14 on: no committed point may ever sit in UNKNOWN fog beyond ±0.75 m of " +
            "the pose altitude", 0, w.blindCommits)
        assertTrue("FIX 14 on never crosses into the blind fog over the wall (honest stall instead): " +
            "maxChosenNorth=${w.maxChosenNorth}", !w.arrived && w.maxChosenNorth < 4.0f)
        assertTrue("an honest stall (LOOK/STUCK) must be reached", w.sawStuck)
    }

    @Test fun preFixReproducesTheBlindFogClimbClass() {
        // non-vacuity control: with cfg.blindBandVeto=false (pre-FIX) the identical scene commits
        // climb polylines whose gained altitude sits in UNKNOWN fog — the eval_full2 pathology,
        // reproduced end-to-end (the top-scored fwd/down primitive climbing beside the seen pocket).
        val g = climbScene("SOLID")
        val w = driveWalk(g, preFixCfg, cycles = 60, goalN = 8f, goalD = poseD)
        assertTrue("pre-FIX must commit into UNKNOWN fog beyond the band (else the fixture proves " +
            "nothing): blindCommits=${w.blindCommits}", w.blindCommits > 0)
        assertTrue(w.maxChosenUp > BlindBandVeto.BAND_HALF_M)
    }

    @Test fun inBandGapCommitStillPasses() {
        // same corridor with a wide in-band hole: the pre-existing rules thread it, FIX 14 vetoes
        // the climb into the fog ABOVE the hole (correctly — it is unseen) but the in-band commits
        // pass every cycle and the run arrives with zero blind-fog violations. (rejBandTotal is > 0
        // here by design: the climb survivor keeps reaching the battery each cycle and must lose.)
        val g = climbScene("GAP")
        val w = driveWalk(g, envCfgNoThin, cycles = 120, goalN = 8f, goalD = poseD)
        assertEquals("in-band gap threading must produce zero blind-fog violations", 0, w.blindCommits)
        assertTrue("the in-band gap must be threadable to arrival (committed=${w.committed})", w.arrived)
    }

    @Test fun seenFreeAboveBandLegalizesClimbCommit() {
        // altitude alone is legal: same scene with everything above the band SEEN (painted FREE,
        // no blocking wall) — FIX 14 stays on, the planner still commits out-of-band climb points,
        // zero blind-fog violations, arrival unaffected.
        val g = climbScene("FREE")
        val w = driveWalk(g, envCfgNoThin, cycles = 60, goalN = 8f, goalD = poseD)
        assertEquals(0, w.blindCommits)
        assertTrue("with everything above the band seen, out-of-band climb commits must still happen " +
            "(maxChosenUp=${w.maxChosenUp})", w.maxChosenUp > BlindBandVeto.BAND_HALF_M)
        assertTrue("arrived=${w.arrived}", w.arrived)
    }
}
