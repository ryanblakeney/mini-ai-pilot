package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 15 pins (t_bd5a3add class B1 — smoke27/seed5022 mid-route BACKUP-BRAKING STARVATION AT
 * MIXED-PAINT EDGES). cfg.backupPerSampleGrace (default ON) extends the FIX 12 graced backup
 * verdict to ANY pose as a PER-SAMPLE rule: a candidate whose braking line fails plain
 * RyanSafeCheck.backupSafe ONLY on UNKNOWN offenders within BACKUP_OFFENDER_GRACE_M = 0.6 m of
 * the CURRENT pose commits — WITHOUT the ring-majority (>= 4/8 UNKNOWN) blind-fog eligibility.
 * The live proof: at (0.388, -2.32, -4.05) the ring was majority-FREE (disk=FFFUUFUUU at the
 * first-fail commit point), so FIX 12 could never fire, while the braking lines crossed the
 * pose-fog cells just beyond the painted edge: rejBackup 24-27/tick for 11 s with gt_min >= 1.6 m.
 *
 * These grids mirror that state: a FREE volume with the pose-center fog MAP-1 leaves behind
 * (the camera cannot retrodict the cells it starts on) and NO majority-UNKNOWN ring, so
 * poseRingIsBlindFog = false and any behavior difference is the per-sample arm alone.
 * The corridor-pin class (Plan3dRouteCorridorEscapeTest) is untouched: its offenders are OCC
 * once painted or UNKNOWN beyond 0.6 m — both stay fatal here by construction (tests d/e).
 */
class Plan3dFix15PerSampleBackupGraceTest {

    private fun cfgDir() = PlanConfig(fwdSpeeds = listOf(0f, 2.6f), rightSpeeds = listOf(0f),
        downRates = listOf(0f), yawRates = listOf(0f), horizAccelCap = 3f)

    /**
     * Mixed-paint-edge mirror: pose (0,0,-1) on its own UNKNOWN fog cell plus one UNKNOWN at
     * (0.375, -0.125) — everything else known-FREE, ring majority-FREE (blindFog=false). The
     * fwd-1.5 braking line crosses exactly those UNKNOWN-only offenders within 0.6 m of the pose.
     */
    private fun mixedEdgeGrid(): TestGrid {
        val g = TestGrid()
        g.box(-12f, 12f, -12f, 12f, -1.5f, -0.5f, CellState.FREE)
        g.set(0f, 0f, -1f, CellState.UNKNOWN)
        g.set(0.375f, -0.125f, -1f, CellState.UNKNOWN)
        return g
    }

    private fun tagSpeed(tag: String?): Double =
        Regex("v=([0-9.]+)").find(tag ?: "")?.groupValues?.get(1)?.toDoubleOrNull() ?: -1.0

    /** (a) GREEN unit: UNKNOWN-only offenders within 0.6 m certify the forward commit even with
     *  the FIX 12 ring grace OFF (the live eligibility state at the stall — ring majority-FREE). */
    @Test fun perSampleArmCertifiesMixedEdgeForwardCommit() {
        var t = 0L
        val p = PilotPlanner(mixedEdgeGrid(), cfgDir().copy(backupPoseGrace = false,
            backupPerSampleGrace = true), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull("FIX 15: per-sample grace must commit on the mixed-edge grid", out.chosen)
        assertTrue("the commit must be the FORWARD candidate (tag=${out.tag})",
            tagSpeed(out.tag) > 0.5)
        assertTrue("no candidate may still fail the per-sample backup gate here (rejBackup=${p.rejBackup})",
            p.rejBackup == 0)
    }

    /** (b) RED unit on the SAME grid/map: frozen semantics (both graces off) starves — this is
     *  exactly the de8b644 live behavior the FIX 15 arm resolves. */
    @Test fun frozenPathStillStarvesOnSameGrid() {
        var t = 0L
        val p = PilotPlanner(mixedEdgeGrid(), cfgDir().copy(backupPoseGrace = false,
            backupPerSampleGrace = false), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertTrue("frozen semantics: the UNKNOWN-crossed forward line must not commit (tag=${out.tag})",
            out.chosen == null || tagSpeed(out.tag) < 0.5)
        assertTrue("the BACKUP gate must be the rejecting one (rejBackup=${p.rejBackup})", p.rejBackup > 0)
    }

    /** (c) the EVAL cfg (both arms ON, as plan3dPlanConfig wires it) commits forward on the
     *  mixed edge — the ring arm alone cannot (blindFog=false), so it is the FIX 15 arm. */
    @Test fun defaultCfgCommitsForwardWithoutRingEligibility() {
        var t = 0L
        val p = PilotPlanner(mixedEdgeGrid(), cfgDir().copy(backupPoseGrace = true,
            backupPerSampleGrace = true), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertNotNull("default cfg must commit on the mixed-edge grid", out.chosen)
        assertTrue("forward commit expected via the per-sample arm, tag=${out.tag}", tagSpeed(out.tag) > 0.5)
    }

    /** (d) an UNKNOWN offender BEYOND the 0.6 m per-sample cap stays fatal (lookable fog is
     *  never graced — the corridor-escape crash class keeps its rejection). */
    @Test fun unknownBeyondCapStillFatal() {
        var t = 0L
        val g = mixedEdgeGrid()
        g.set(0.875f, -0.125f, -1f, CellState.UNKNOWN) // ~0.89 m from pose — beyond the cap
        val p = PilotPlanner(g, cfgDir().copy(backupPoseGrace = false,
            backupPerSampleGrace = true), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertTrue("UNKNOWN beyond 0.6 m must veto the forward candidate (tag=${out.tag})",
            out.chosen == null || tagSpeed(out.tag) < 0.5)
        assertTrue("the backup gate must be the rejecting one (rejBackup=${p.rejBackup})", p.rejBackup > 0)
    }

    /** (e) an OCCUPIED offender inside the cap stays fatal — a known hazard is never graced. */
    @Test fun occupiedWithinCapStillFatal() {
        var t = 0L
        val g = mixedEdgeGrid()
        g.set(0.125f, -0.125f, -1f, CellState.FREE)
        g.set(0.5f, -0.125f, -1f, CellState.OCCUPIED) // 0.51 m — well inside the cap
        val p = PilotPlanner(g, cfgDir().copy(backupPoseGrace = false,
            backupPerSampleGrace = true), StraightLineRoute(), RyanSafeCheck()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        assertTrue("OCCUPIED within the cap must veto the forward candidate (tag=${out.tag})",
            out.chosen == null || tagSpeed(out.tag) < 0.5)
        assertTrue("something must reject it (rejBackup=${p.rejBackup} rejCollide=${p.rejCollide})",
            p.rejBackup + p.rejCollide > 0)
    }
}
