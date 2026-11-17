package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.Behavior
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX I (t_bd5a3add): the eval runner's gate wiring and ground-plane veto removal, exercised
 * against the REAL frozen PilotPlanner (read-only use, :pilot untouched).
 *
 *  BUG 1: the crash-contact gate is exactly `cfg.crashContactM > 0f` (PilotPlanner.kt:184) —
 *         a later silent override to 0f turns BOTH the collision envelope and the backup-line
 *         envelope off. plan3dPlanConfig() is now the single construction site; these tests pin
 *         the carried value and demonstrate gate-ON stall vs gate-OFF (0f) commit.
 *  BUG 2: an OCCUPIED ground cell in the drone's OWN column (~0.06 m from worldPoints[0],
 *         smoke8/9 shape) makes every envelope-checked primitive self-collide at the pose —
 *         all-reject forever. clearGroundPlane() (runner-only, public updateCell surface)
 *         pushes the ground surface band back to FREE, and the forward primitives commit again.
 */
class Plan3dGateGroundTest {

    private val now = 10_000L

    private fun freeCell(g: RollingGrid, n: Float, e: Float, d: Float) =
        g.updateCell(VoxelKeys.keyOf(g.cfg, n, e, d), -1.0f, now)   // <= freeAt => FREE

    private fun occCell(g: RollingGrid, n: Float, e: Float, d: Float) =
        g.updateCell(VoxelKeys.keyOf(g.cfg, n, e, d), g.cfg.lHit, now)

    private fun plannerFor(g: RollingGrid, contactM: Float): PilotPlanner =
        PilotPlanner(g, plan3dPlanConfig(contactM), RyanAstar(), RyanSafeCheck()) { now }

    /**
     * Set the grid's ring origin WITHOUT inserting evidence: an all-zero-confidence DepthFrame
     * is skipped by the conf gate, so this only unlocks world query() (UNKNOWN until the first
     * update() establishes the ring origin). The closed loop gets this from real depth ingests.
     */
    private fun primeRing(g: RollingGrid, poseN: Float, poseE: Float, poseD: Float) {
        val df = com.ryan.dronerelay.pilot.map.DepthFrame(
            now, 2, 2, 1f, 1f, 0.5f, 0.5f, FloatArray(4) { 10f }, FloatArray(4) { 0f })
        g.update(com.ryan.dronerelay.pilot.map.GridPose(now, poseN, poseE, poseD, 0f, 0f), df)
    }

    // ---- BUG 1: the FINAL config actually carries the envelope margin ----

    @Test fun runnerConfigCarriesEnvelopeMarginGateOn() {
        val cfg = plan3dPlanConfig(0.35f)
        assertEquals(0.35f, cfg.crashContactM, 1e-6f)
        // PilotPlanner gates on exactly this field being > 0 (collision + backup envelope).
        assertTrue("gate switch must be > 0", cfg.crashContactM > 0f)
        // the other clearance margins the gates use are non-zero in the frozen defaults:
        assertTrue(cfg.pathMargin > 0f)
        assertTrue(cfg.brakingCheckRadius > 0f)
        assertTrue(cfg.speedRuleMargin > 0f)
        // the documented minimum for a silent-OFF regression: factory must not drop the margin
        assertEquals(0f, plan3dPlanConfig(0f).crashContactM, 1e-6f)   // 0f passthrough = gate off, only via explicit --plan-contact-m 0
    }

    // ---- BUG 2: ground cells under the pose veto everything until the plane is cleared ----

    @Test fun groundCellsUnderPoseVetoAllUntilGroundPlaneCleared() {
        val g = RollingGrid(GridConfig())
        val groundD = -4.625f          // ground-surface cell-centre row (down POSITIVE)
        val poseD = -4.685f            // hover pose 0.06 m ABOVE the ground cell centre
        for (i in -4..4) for (j in -4..4) {
            occCell(g, i * 0.25f, j * 0.25f, groundD)        // ground surface row
            occCell(g, i * 0.25f, j * 0.25f, groundD + 0.25f) // one row below: still band
            occCell(g, i * 0.25f, j * 0.25f, groundD + 0.50f) // deeper: solid earth, stays OCC
        }
        primeRing(g, 0f, 0f, poseD)
        val state = RobotState(now, 0f, 0f, poseD, 0f, 0f, 0f, 0f)

        // BROKEN shape: envelope ON at the runner margin, ground unmoved -> nothing commits.
        val broken = plannerFor(g, 0.35f)
        val brokenOut = broken.planDetailed(state, 8f, 0f, poseD, now)
        assertNull("ground band must veto every primitive before the fix", brokenOut.chosen)
        assertTrue("expected mass collision rejects, got ${broken.rejCollide}", broken.rejCollide >= 100)

        // Runner-only fix: ground plane at the surface-cell elevation.
        val cleared = clearGroundPlane(g, groundD, now)
        assertEquals(162, cleared)                                  // surface row + one below
        assertEquals(81, g.occupiedCount(now))                      // deep earth stays OCCUPIED

        val fixed = plannerFor(g, 0.35f)
        val out = fixed.planDetailed(state, 8f, 0f, poseD, now)
        assertNotNull("at least one forward primitive must commit after the ground clear", out.chosen)
        assertEquals(Behavior.CRUISE, out.behavior)
        assertTrue("committed cmd must be forward motion", out.cmd.fwd > 0.05f)
        // deep earth (one row below the cleared band) legitimately collides a few candidates —
        // what matters is NOT all-reject (broken case was 135/135 collision rejects).
        assertTrue("collision rejects must be small vs all-reject (${fixed.rejCollide})", fixed.rejCollide < 70)
    }

    // ---- BUG 1 demonstrated: same scene, gate ON stalls, BROKEN 0f gate commits ----

    @Test fun gateOnStallsWhereBrokenZeroGateCommits() {
        val g = RollingGrid(GridConfig())
        val poseD = -4.7f
        // FREE corridor the forward line flies through: the cells containing the samples at
        // e=0, down -4.7 (centres on the 0.125/0.125/-4.625 lattice) PLUS the row at e=-0.125
        // (RyanSafeCheck's braking scan samples 0.3 m around the line), plus a left detour.
        for (i in 0..24) freeCell(g, 0.125f + i * 0.25f, 0.125f, -4.625f)
        for (i in 0..10) freeCell(g, 0.125f + i * 0.25f, -0.125f, -4.625f)
        for (j in 1..5) freeCell(g, 0.125f, -0.125f - j * 0.25f, -4.625f)
        // one OCCUPIED cell inside the start bubble: its volume sits exactly 0.50 m from the
        // fly line -> past the 0.3 backup scan and the 0.3 start-bubble backstop, INSIDE a
        // 0.6 envelope. Only the crash-contact gate can see it.
        occCell(g, 0.125f, 0.625f, -4.625f)
        primeRing(g, 0f, 0f, poseD)
        val state = RobotState(now, 0f, 0f, poseD, 0f, 0f, 0f, 0f)

        // gate ON (non-zero margin): the pose itself is inside the envelope -> honest stall.
        val on = plannerFor(g, 0.6f)
        val onOut = on.planDetailed(state, 8f, 0f, poseD, now)
        assertNull("envelope gate ON must reject the graze", onOut.chosen)
        assertTrue("contact rejections must be counted (gate ran)", on.rejContact >= 1)

        // BROKEN combination (the proven 0f override): gate fully OFF, same grid — the SAME
        // candidate that the gate rejected now commits, grazing the OCCUPIED cell volume.
        val off = plannerFor(g, 0f)
        val offOut = off.planDetailed(state, 8f, 0f, poseD, now)
        assertNotNull("gate OFF (0f) must commit through the envelope — degenerate proof", offOut.chosen)
        assertTrue(offOut.tag!!.contains("cruise"))
        assertEquals("gate OFF must count zero contact rejects", 0, off.rejContact)
    }
}
