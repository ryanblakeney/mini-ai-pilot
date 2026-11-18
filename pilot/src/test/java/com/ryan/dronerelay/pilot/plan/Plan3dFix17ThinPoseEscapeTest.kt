package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 17 (t_bd5a3add, eval_full5 seeds 5020/5030): cfg.thinPoseEscape — pose-inside-thin-envelope
 * NON-APPROACH escape for the thin commit arm.
 *
 * THE TRAP (pinned by the OFF tests): when the pose itself sits inside the ThinBlobClearance smear
 * envelope (requiredM(0.65) = 1.10 m from a THIN OCC blob), EVERY candidate violates the thin arm
 * at worldPoints[0] (every polyline starts at the pose), so the frozen rule rejects everything at
 * the first sample — a permanent honest stall (live: 5020/5030 pose clearances 0.949 / 0.893 m).
 *
 * THE FIX (pinned by the ON tests): with cfg.thinPoseEscape (default ON, envelope-live only) the
 * thin arm for BOTH the chosen polyline AND the backup braking line relaxes to STRICT
 * NON-APPROACH: a sample passes iff its normal thin check passes OR its squared thin distance is
 * >= the pose's squared thin distance - 1e-3. Approaching samples stay vetoed; the raw
 * CrashEnvelope stays hard; outside escape mode nothing changes at all (far-pose pin).
 *
 * Synthetic geometry: one 1-cell THIN column, pose exactly 1.00 m from its cell VOLUME — inside
 * the 1.10 thin envelope, outside the 0.65 raw envelope (probe-verified trap anatomy). A
 * horizonS = 0.5 config keeps the approaching (fwd>0) survivor's samples inside the raw envelope
 * so its rejection is attributable to the THIN arm, not the raw one.
 */
class Plan3dFix17ThinPoseEscapeTest {

    private companion object {
        const val CONTACT_M = 0.65f                       // live margin
        const val POSE_N = 1.125f                         // column-cell n centre (so gn = 0 at the pose)
        const val POSE_E = 0.0f                           // 1.00 m west of the column face e = 1.0
        const val POSE_D = -1.0f
        const val YAW_EAST = 90f                          // forward points AT the column -> approaching primitives exist
        const val POSE_THIN_SQ = 1.0f                     // pose -> thin cell VOLUME distance squared = 1.00^2
        const val NON_APPROACH_EPS = 1e-3f                // mirrors PilotPlanner.THIN_ESC_NON_APPROACH_EPS_SQ

        /** Short horizon: the fwd=0.4 survivor reaches 0.2 m -> 0.80 m from the column: raw-clear, thin-guilty. */
        fun cfg(escape: Boolean) = PlanConfig(
            crashContactM = CONTACT_M,
            horizonS = 0.5f,
            thinPoseEscape = escape,
        )
    }

    /** freeRoom + a single 1x1-cell THIN OCC column at n [1.0,1.25) x e [1.0,1.25) x full wall height. */
    private fun thinColumnScene(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(1.0f, 1.25f, 1.0f, 1.25f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    private fun plannerFor(g: TestGrid, cfg: PlanConfig): PilotPlanner =
        PilotPlanner(g, cfg, RyanAstar(cfg), RyanSafeCheck()) { 0L }

    private fun committedSpec(cfg: PlanConfig, tag: String): PrimitiveSpec {
        val idx = tag.substringAfter("primitive#").takeWhile { it.isDigit() }.toInt()
        val c = PrimitiveLibrary.shared(cfg).forYaw(YAW_EAST, RoutePoint(POSE_N, POSE_E, POSE_D)).first { it.index == idx }
        return c.spec
    }

    /** Every sample of both committed polylines keeps minThinDistanceSqToThin >= floor. */
    private fun assertNonApproach(g: TestGrid, cfg: PlanConfig, out: PlanOutput, floorSq: Float) {
        val pts = (out.chosen ?: emptyList()) + (out.backup ?: emptyList())
        assertTrue("committed output must carry polylines", (out.chosen?.size ?: 0) > 0)
        for (p in pts) {
            val sq = ThinBlobClearance.minThinDistanceSqToThin(g, p.north, p.east, p.down, CONTACT_M, 0L, cfg.cell)
            assertTrue("committed sample (${p.north},${p.east},${p.down}) thinDistSq=$sq approaches below pose floor ${floorSq - 0.01f}",
                sq >= floorSq - 0.01f)
        }
    }

    // ------------------------------------------------------------------ (b) synthetic unit geometry

    /**
     * FROZEN TRAP PIN: pose 1.00 m from the thin column (inside 1.10, outside 0.65), escape OFF ->
     * every candidate is thin-vetoed at worldPoints[0] and NOTHING commits (the 5020/5030 anatomy).
     */
    @Test fun t1_synthetic_escapeOff_everyCandidateVetoedAtPoseSample() {
        val g = thinColumnScene()
        val cfg = cfg(escape = false)
        // pin the trap anatomy first: pose raw-clear but inside the thin smear envelope
        assertTrue("pose must stay outside the RAW crash envelope",
            CrashEnvelope.pointClear(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, cfg.cell))
        assertFalse("pose must sit INSIDE the thin smear envelope",
            ThinBlobClearance.pointClear(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, cfg.cell))
        assertEquals("pose thin distance^2 must be 1.00^2", POSE_THIN_SQ,
            ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, cfg.cell), 1e-5f)

        val p = plannerFor(g, cfg)
        val out = p.planDetailed(robotAt(POSE_N, POSE_E, POSE_D).copy(yawDeg = YAW_EAST), POSE_N, 6.0f, POSE_D, 0L)
        assertFalse("escape-OFF must reproduce the frozen total wipeout (no commit)",
            out.tag?.startsWith("cruise") == true)
        assertTrue("the thin arm must be what wiped the survivors out (rejContact > 0)", p.rejContact > 0)
    }

    /**
     * ESCAPE ON PIN: the same pose commits a NON-APPROACHING (lateral, fwd = 0) primitive; both
     * committed polylines keep minThinDistanceSq >= pose^2 - eps; the new thin_esc= diag is present;
     * the directly-approaching survivor (fwd>0: pc 0.80 m from the column) stays vetoed by the
     * non-approach clause itself (unit-level), never by luck of the scorer.
     */
    @Test fun t2_synthetic_escapeOn_commitsNonApproach_approachingStillRejected() {
        val g = thinColumnScene()
        val cfg = cfg(escape = true)
        val p = plannerFor(g, cfg)
        val out = p.planDetailed(robotAt(POSE_N, POSE_E, POSE_D).copy(yawDeg = YAW_EAST), POSE_N, 6.0f, POSE_D, 0L)
        assertTrue("escape-ON must commit motion: ${out.tag}", out.tag?.startsWith("cruise") == true)
        val spec = committedSpec(cfg, out.tag!!)
        assertEquals("committed primitive must be lateral/vertical (fwd = 0), never straight at the column: spec=${spec.fwd}/${spec.right}/${spec.down}",
            0f, spec.fwd, 1e-6f)
        assertTrue("committed primitive must carry motion (right or down nonzero)",
            spec.right != 0f || spec.down != 0f || spec.yawRate != 0f)
        assertNonApproach(g, cfg, out, POSE_THIN_SQ)
        assertTrue("escape-ON tag must carry the new thin_esc= diag field", out.tag!!.contains("thin_esc="))
        assertTrue("escape-passed thin samples must be counted", p.thinEscPasses > 0)

        // unit-level pin: the approaching fwd=0.4 survivor passes the RAW envelope (0.80 m > 0.65)
        // but is vetoed by the escape rule itself: its commit sample is strictly closer to the thin
        // cell VOLUME than the pose -> minSq < poseSq - eps -> non-approach FAILS.
        val lib = PrimitiveLibrary.shared(cfg)
        val approaching = lib.forYaw(YAW_EAST, RoutePoint(POSE_N, POSE_E, POSE_D)).first {
            it.spec.fwd > 0f && it.spec.right == 0f && it.spec.down == 0f && it.spec.yawRate == 0f
        }
        val pc = approaching.worldPoints.last()
        assertTrue("approaching survivor must stay raw-clear (else this pin decays into the raw arm)",
            CrashEnvelope.pointClear(g, pc.north, pc.east, pc.down, CONTACT_M, 0L, cfg.cell))
        assertFalse("approaching survivor must violate the thin rule",
            ThinBlobClearance.pointClear(g, pc.north, pc.east, pc.down, CONTACT_M, 0L, cfg.cell))
        val pcSq = ThinBlobClearance.minThinDistanceSqToThin(g, pc.north, pc.east, pc.down, CONTACT_M, 0L, cfg.cell)
        assertTrue("approaching commit sample minSq=$pcSq must be rejected by the non-approach floor ${POSE_THIN_SQ - NON_APPROACH_EPS}",
            pcSq < POSE_THIN_SQ - NON_APPROACH_EPS)
    }

    /**
     * FAR-POSE ZERO-EFFECT GUARD PIN: with the pose far from any thin blob (2.25 m from the column
     * face, escape inert by construction), flag ON and flag OFF produce the IDENTICAL commit
     * (same tag, same polyline) — the flag can never silently relax a non-trap cycle.
     */
    @Test fun t3_farPose_zeroEffect_sameCommitOnAndOff() {
        val g = thinColumnScene()
        val poseE = 3.5f                                  // 3.5 - 1.25 = 2.25 m from the cell VOLUME > 1.10
        assertTrue("far pose must be thin-clear", ThinBlobClearance.pointClear(g, POSE_N, poseE, POSE_D, CONTACT_M, 0L, 0.25f))
        val on = plannerFor(g, cfg(escape = true))
        val off = plannerFor(g, cfg(escape = false))
        val st = robotAt(POSE_N, poseE, POSE_D).copy(yawDeg = YAW_EAST)
        val a = on.planDetailed(st, POSE_N, 6.5f, POSE_D, 0L)
        val b = off.planDetailed(st, POSE_N, 6.5f, POSE_D, 0L)
        assertTrue("a motion primitive must commit in this scenario: ${a.tag}", a.tag?.startsWith("cruise") == true)
        assertFalse("escape must NOT be active far from thin space (no thin_esc= diag)", a.tag!!.contains("thin_esc="))
        assertEquals("escape flag must have ZERO observable effect at a far pose", a.tag, b.tag)
        assertEquals(a.chosen, b.chosen)
        assertEquals(a.backup, b.backup)
    }

    // ------------------------------------------------------------------ minThinDistanceSqToThin unit pins

    /**
     * NEW API PINS: exact pose value; sentinel (>= requiredM^2) when nothing thin is in range or the
     * envelope is degenerate; the verdict agrees with the frozen pointClear on both sides of the
     * envelope (pointClear == (min > requiredSq) up to the same EPS the rule has always used).
     */
    @Test fun t4_minThinDistanceSqToThin_valuesAndSentinel() {
        val g = thinColumnScene()
        val reqSq = ThinBlobClearance.requiredM(CONTACT_M).let { it * it }
        assertEquals("pose value", 1.0f,
            ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, 0.25f), 1e-5f)
        assertTrue("far point must return the sentinel >= requiredM^2",
            ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, 3.5f, POSE_D, CONTACT_M, 0L, 0.25f) >= reqSq)
        assertEquals("envelope-off must return the sentinel", Float.MAX_VALUE,
            ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, POSE_E, POSE_D, 0f, 0L, 0.25f), 0f)
        // agreement with the frozen pointClear verdict just inside/outside the envelope
        val inside = ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, 0.25f)
        val outside = ThinBlobClearance.minThinDistanceSqToThin(g, POSE_N, 3.5f, POSE_D, CONTACT_M, 0L, 0.25f)
        assertEquals("pointClear must agree with min > requiredM^2 inside", false,
            ThinBlobClearance.pointClear(g, POSE_N, POSE_E, POSE_D, CONTACT_M, 0L, 0.25f) && inside <= reqSq + 1e-4f)
        assertTrue("pointClear must be clear outside",
            ThinBlobClearance.pointClear(g, POSE_N, 3.5f, POSE_D, CONTACT_M, 1L, 0.25f) && outside >= reqSq)
    }
}
