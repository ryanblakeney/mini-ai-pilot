package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * FIX 12 pins (t_bd5a3add smoke23 spawn-in-fog freeze, BACKUP corridor arm). New suite by design;
 * the frozen suites keep the grace-OFF semantics. cfg.backupPoseGrace (default ON):
 *
 *  - backup gate passes when EVERY offending braking-line sample (RyanSafeCheck's own arithmetic:
 *    no known-FREE cell centre within 0.3 m) is UNKNOWN-only AND within POSE_BACKUP_GRACE = 0.5 m
 *    of the CURRENT pose — the ring MAP-1 can never paint (minRay/pose shadow). Eligibility is
 *    gated on blind-fog evidence (majority of the ring itself UNKNOWN): merely-unpainted lookable
 *    fog is never graced (Plan3dRouteCorridorEscapeTest box_contact class).
 *  - the speed gate takes max(backup.maxSafeSpeed, graced ray-walk): ring UNKNOWN skipped, the
 *    first non-FREE beyond the ring sets the free distance, OCCUPIED gives 0.
 *  - OCCUPIED is never graced; UNKNOWN beyond 0.5 m is never graced; OFF = byte-identical frozen.
 */
class Plan3dFix12BackupGraceTest {

    /**
     * Spawn-in-fog mirror: FREE everywhere EXCEPT the ~0.5 m ring of UNKNOWN cells around the
     * pose (0,0,-1) — exactly what MAP-1 produces at spawn (minRay shadow + camera 0.30 m ahead)
     * and the configuration that froze 17/23 live eval seeds.
     */
    private fun spawnFogGrid(): TestGrid {
        val g = TestGrid()
        g.box(-4f, 4f, -4f, 4f, -1.5f, -0.5f, CellState.FREE)
        var i = -3
        while (i <= 3) {
            var j = -3
            while (j <= 3) {
                var k = -5
                while (k <= -3) {
                    val cn = (i + 0.5f) * 0.25f; val ce = (j + 0.5f) * 0.25f; val cd = (k + 0.5f) * 0.25f
                    if (hypot(hypot(cn.toDouble(), ce.toDouble()), (cd + 1.0).toDouble()) <= 0.55) {
                        g.set(cn, ce, cd, CellState.UNKNOWN)
                    }
                    k++
                }
                j++
            }
            i++
        }
        return g
    }

    /** (a) + (e1) core: backup line whose only offenders are UNKNOWN ring cells commits, grace ON. */
    @Test fun unknownRingBackupCommitsUnderGrace() {
        val g = spawnFogGrid()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull("FIX 12 ON: a braking line whose offenders are UNKNOWN-only and within " +
            "0.5 m of the pose must be graced into a commit (the seed5000 spawn class)", out.chosen)
        assertTrue("commit expected, tag=${out.tag}", out.tag?.startsWith("cruise") == true)
        // the commit also proves the graced speed ray-walk SKIPPED the ring (RyanSafeCheck's own
        // cap on this map is 0 — without the skip the speed gate would have vetoed every candidate).
        assertEquals("no candidate may still fail the graced backup gate here", 0, p.rejBackup)
    }

    /** (b) the identical grid with backupPoseGrace=false starves (current/frozen behavior). */
    @Test fun graceOffSameGridStillStarves() {
        val g = spawnFogGrid()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(backupPoseGrace = false), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("grace OFF = frozen semantics: UNKNOWN on the braking line is unsafe, period", out.chosen)
        assertTrue("the backup gate must be the rejecting one (rejBackup > 0)", p.rejBackup > 0)
        assertEquals("first slice stays fully graced by FIX 11a", 0, p.rejFree)
    }

    /**
     * (c) an UNKNOWN cell BEYOND the 0.5 m grace circle still rejects: braking-line offenders past
     * the ring are never graced (grace never extends into lookable fog). Directional candidate set
     * (accel 8 m/s^2, fwd in {0,4}) so the braking line actually reaches past the ring.
     */
    @Test fun unknownBeyondRingStillRejects() {
        val cfg = PlanConfig(fwdSpeeds = listOf(0f, 4f), rightSpeeds = listOf(0f),
            downRates = listOf(0f), yawRates = listOf(0f), horizAccelCap = 8f)
        val g = spawnFogGrid()
        g.set(1.375f, 0.125f, -1f, CellState.UNKNOWN) // ~1.39 m north — beyond POSE_BACKUP_GRACE
        var t = 0L
        val on = PilotPlanner(g, cfg, StraightLineRoute(), RyanSafeCheck()) { t }
        val outOn = on.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("UNKNOWN beyond the grace circle must veto the commit (grace ON)", outOn.chosen)
        assertTrue("and the backup gate must be the one rejecting (rejBackup > 0)", on.rejBackup > 0)
        val off = PilotPlanner(g, cfg.copy(backupPoseGrace = false), StraightLineRoute(), RyanSafeCheck()) { t }
        assertNull("grace OFF control rejects too", off.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L).chosen)
    }

    /**
     * (d) an OCCUPIED cell inside the 0.5 m pose ring still rejects: a KNOWN hazard is never
     * graced (the reject may be counted by an upstream gate — the commit itself is the contract).
     */
    @Test fun occupiedWithinRingStillRejects() {
        val cfg = PlanConfig(fwdSpeeds = listOf(0f, 1.5f), rightSpeeds = listOf(0f),
            downRates = listOf(0f), yawRates = listOf(0f))
        val g = spawnFogGrid()
        g.set(0.375f, 0.125f, -1f, CellState.OCCUPIED) // 0.395 m from the pose — inside the ring
        var t = 0L
        val on = PilotPlanner(g, cfg, StraightLineRoute(), RyanSafeCheck()) { t }
        val out = on.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("OCCUPIED inside the pose ring must never commit, grace ON (OCC is never graced)", out.chosen)
        assertTrue("something must reject it", on.rejCollide + on.rejFree + on.rejBackup > 0)
        // control: the same grid minus the OCCUPIED cell commits (the OCCUPIED cell is the delta).
        g.set(0.375f, 0.125f, -1f, CellState.FREE)
        val g2 = spawnFogGrid()
        val on2 = PilotPlanner(g2, cfg, StraightLineRoute(), RyanSafeCheck()) { t }
        assertNotNull("control: without the OCCUPIED cell the same candidate commits",
            on2.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L).chosen)
    }

    /**
     * (e) the graced speed ray-walk SKIPS pose-ring UNKNOWN (proven by (a)/(e1): without the skip
     * RyanSafeCheck's own 0-cap vetoes every candidate on this map) but HONORS the free distance
     * beyond 0.5 m: an UNKNOWN wall at 0.625 caps the walk below the candidate's speed -> reject.
     */
    @Test fun gracedSpeedWalkSkipsRingButHonoursFreeDistance() {
        // e1: ring + open FREE beyond -> commit (ring skipped, free distance long).
        val cfg = PlanConfig(fwdSpeeds = listOf(0f, 1.5f), rightSpeeds = listOf(0f),
            downRates = listOf(0f), yawRates = listOf(0f))
        val open = spawnFogGrid()
        var t = 0L
        assertNotNull("e1: with open known-FREE beyond the ring the graced ray-walk must lift the " +
            "speed cap above the candidate's commit velocity",
            PilotPlanner(open, cfg, StraightLineRoute(), RyanSafeCheck()) { t }
                .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L).chosen)
        // e2: known-FREE ends at 0.5-0.75 m (UNKNOWN wall cell beyond the ring) -> cap too low.
        val walled = spawnFogGrid()
        var j = -8
        while (j <= 8) { walled.set(0.625f, j * 0.25f + 0.125f, -1f, CellState.UNKNOWN); j++ }
        val p = PilotPlanner(walled, cfg, StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNull("e2: UNKNOWN beyond 0.5 m ends the graceful free-distance walk -> speed veto", out.chosen)
        assertTrue("e2: the SPEED gate must be the one rejecting (rejSpeed > 0, backup was graced)",
            p.rejSpeed > 0)
    }
}
