package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/**
 * FIX 11 pins (t_bd5a3add smoke23 spawn-in-fog freeze, D1 closure). New suite by design —
 * frozen suites pin the old first-slice semantics and must keep passing untouched; the two
 * locked rules proven by Plan3dSpawnReplayProbeTest are pinned here:
 *
 *  11a first-slice POSE GRACE (cfg.firstSlicePoseGrace, default ON): a first-slice cell passes
 *     the commit KNOWN gate when it is NOT OCCUPIED AND (known-FREE OR within
 *     FIRST_SLICE_POSE_GRACE = 0.5 m of the CURRENT pose). Rationale: MAP-1 cannot retrodict
 *     cells inside minRay/pose shadow — the cells the drone stands on are UNKNOWN at spawn, so
 *     the frozen all-known-free first-slice rule can NEVER legally move a spawn-in-fog pose
 *     (replay: 21-25k first-slice rejections / 300 ticks, only 11-17 commits). Grace is
 *     commit-gate ONLY: UNKNOWN stays unsafe for the backup corridor, and OCCUPIED is NEVER
 *     graced. Grace OFF = byte-identical frozen behavior.
 *
 *  11b twin-actuation floor: the Blocks twin attenuates sub-0.35 m/s commands and the
 *     constant-accel ramp commits the v=0.4 primitives at ~0.33 m/s slice-average, so slow
 *     commits physically never actuate. A committed nonzero motion command is scaled up ALONG
 *     its own direction to >= TWIN_ACTUATION_FLOOR_MPS = 0.4 m/s; direction untouched, zero
 *     commands (hover/LOOK/backup-stop) never floored.
 */
class Plan3dFix11GraceAndFloorTest {

    // ---------- 11a: first-slice pose grace ----------

    /** All-UNKNOWN map: the spawn-in-fog class. Grace ON must commit; grace OFF must starve. */
    @Test fun spawnInFogCommitsUnderGrace() {
        val g = TestGrid() // nothing painted: the whole map is UNKNOWN (spawn in fog)
        var t = 0L
        val on = PilotPlanner(g, PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull("grace ON: a candidate whose first slice is all UNKNOWN-but-not-occupied must commit", on.chosen)
        assertTrue("commit tag expected: ${on.tag}", on.tag?.startsWith("cruise") == true)

        val off = PilotPlanner(g, PlanConfig(firstSlicePoseGrace = false), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("grace OFF = frozen semantics: UNKNOWN first slice starves every candidate", off.chosen)
    }

    /** Grace OFF is byte-identical on the frozen fog fixtures (no behavior shift when OFF). */
    @Test fun graceOffKeepsFrozenKnownFreeSemantics() {
        val g = TestGrid()
        var t = 0L
        var offFreeRej = 0
        val off = PilotPlanner(g, PlanConfig(firstSlicePoseGrace = false), StraightLineRoute(), AllClearBackup()) { t }
        val out = off.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        offFreeRej = off.rejFree
        assertEquals("OFF: every one of the 135 candidates rejected on the first-slice KNOWN gate", 135, offFreeRej)
        assertTrue("OFF brakes to hover", out.cmd.fwd == 0f && out.cmd.right == 0f)
        // OFF vs OFF again: byte-identical determinism of the frozen path
        val out2 = off.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, t + 200L)
        assertEquals(out.tag?.take(20), out2.tag?.take(20))
    }

    /** OCCUPIED is NEVER graced: standing inside an occupied cell brakes to hover, both flag states. */
    @Test fun graceNeverHonorsOccupied() {
        val g = TestGrid()
        g.set(0f, 0f, -1f, CellState.OCCUPIED) // the drone's own cell is OCCUPIED (pose not clear)
        var t = 0L
        val on = PilotPlanner(g, PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("pose inside OCC must never commit, grace or no grace", on.chosen)
        val off = PilotPlanner(g, PlanConfig(firstSlicePoseGrace = false), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull(off.chosen)
    }

    /** UNKNOWN beyond FIRST_SLICE_POSE_GRACE still rejects (the far arm of the rule). */
    @Test fun unknownBeyondGraceStillRejects() {
        // fast custom library so first-slice samples actually leave the 0.5 m grace circle:
        // horizAccelCap 8 -> pf(t=.5s) = 0.1*(0.8+1.6+2.4+3.2+4.0) = 1.2 m past the pose.
        val cfg = PlanConfig(horizAccelCap = 8f, fwdSpeeds = listOf(0f, 4f),
            rightSpeeds = listOf(0f), downRates = listOf(0f), yawRates = listOf(0f))
        val g = TestGrid() // all UNKNOWN; paint FREE only within the 0.5 m grace circle region
        var i = -3
        while (i <= 4) {
            var j = -3
            while (j <= 3) {
                val n = i * 0.25f; val e = j * 0.25f
                if (hypot(n.toDouble(), e.toDouble()) <= 0.5) g.set(n, e, -1f, CellState.FREE)
                j++
            }
            i++
        }
        var t = 0L
        val out = PilotPlanner(g, cfg, StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("UNKNOWN first-slice cells beyond the pose-grace circle must still reject", out.chosen)
    }

    /** Grace NEVER leaks into the backup: UNKNOWN beyond the slice stays unsafe for backup. */
    @Test fun graceDoesNotLeakIntoBackup() {
        val g = TestGrid() // all UNKNOWN: first slice graced, but no backup corridor is known-free
        var t = 0L
        val planner = PilotPlanner(g, PlanConfig(), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = planner.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("RyanSafeCheck backup must still brake: UNKNOWN is unsafe there", out.chosen)
        assertTrue("backup gate must be the one rejecting (rejBackup > 0), not the first slice", planner.rejBackup > 0)
        assertEquals("first-slice gate must be fully graced here", 0, planner.rejFree)
    }

    // ---------- 11b: twin-actuation speed floor ----------

    private fun floorLibCfg() = PlanConfig(
        fwdSpeeds = listOf(0f, 0.4f), rightSpeeds = listOf(0f, 0.4f),
        downRates = listOf(0f), yawRates = listOf(0f),
        commitSpeedFloorMps = 0.4f) // the runner sets exactly this on every twin path

    /** Floor OFF (default 0): the 0.33 commit passes through byte-identical (frozen semantics). */
    @Test fun floorOffPassesSlowCommitsThroughUntouched() {
        val g = FixtureGrids.freeRoom()
        var t = 0L
        val out = PilotPlanner(g, PlanConfig(fwdSpeeds = listOf(0f, 0.4f), rightSpeeds = listOf(0f, 0.4f),
            downRates = listOf(0f), yawRates = listOf(0f)), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull(out.chosen)
        assertTrue("floor OFF: frozen 0.33 commit unchanged (got ${out.cmd.fwd})",
            abs(out.cmd.fwd - 0.33f) < 1e-3f)
    }

    /** fwd-only commit: the 0.4 m/s primitive ramps to 0.33 m/s slice-average -> floored to 0.4. */
    @Test fun committedForwardCommandMeetsActuationFloor() {
        val g = FixtureGrids.freeRoom()
        var t = 0L
        val out = PilotPlanner(g, floorLibCfg(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull("free room must commit", out.chosen)
        assertTrue("committed fwd must be floored to >= 0.4 (was ${out.cmd.fwd})", out.cmd.fwd >= 0.4f - 1e-4f)
        assertTrue("floored fwd must not overshoot the floor for a 0.33 primitive (was ${out.cmd.fwd})",
            abs(out.cmd.fwd - 0.4f) < 1e-4f)
        assertEquals("lateral untouched", 0f, out.cmd.right, 1e-6f)
    }

    /** Right-only commit (goal east): floor raises the sub-0.35 lateral the Blocks twin deadzones. */
    @Test fun committedLateralCommandMeetsActuationFloor() {
        val g = FixtureGrids.freeRoom()
        var t = 0L
        val out = PilotPlanner(g, floorLibCfg(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 0f, 6f, -1f, 0L)
        assertNotNull("free room must commit", out.chosen)
        assertTrue("committed right must be floored to >= 0.4 (was ${out.cmd.right})", out.cmd.right >= 0.4f - 1e-4f)
        assertEquals("longitudinal untouched", 0f, out.cmd.fwd, 1e-6f)
    }

    /** Diagonal 0.4/0.4 commits at hypot 0.47 > floor: magnitude AND direction pass through untouched. */
    @Test fun aboveFloorCommandsAreUntouchedAndDirectionPreserved() {
        val g = FixtureGrids.freeRoom()
        var t = 0L
        val cfg = PlanConfig(fwdSpeeds = listOf(0.4f), rightSpeeds = listOf(0.4f),
            downRates = listOf(0f), yawRates = listOf(0f))
        val out = PilotPlanner(g, cfg, StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 6f, -1f, 0L)
        assertNotNull(out.chosen)
        val v = hypot(out.cmd.fwd.toDouble(), out.cmd.right.toDouble())
        assertTrue("0.47 primitive must NOT be scaled (was $v)", abs(v - 0.4667) < 0.01)
        assertTrue("direction preserved: fwd=${out.cmd.fwd} right=${out.cmd.right}",
            abs(out.cmd.fwd - out.cmd.right) < 1e-6f)
    }

    /** Stop semantics: a brake-to-hover / LOOK output is a zero command and is NEVER floored. */
    @Test fun stopCommandsAreNeverFloored() {
        val g = FixtureGrids.fogBlock()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(), StraightLineRoute(), AlwaysBrakeBackup()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6.5f, 0f, -1f, 0L)
        assertEquals("every backup fails -> honest zero hover, floor must not touch it", 0f, out.cmd.horiz, 0f)
    }
}
