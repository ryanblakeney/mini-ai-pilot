package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.plan.Behavior
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.EvalVerdict
import com.ryan.dronerelay.pilot.plan3d.VerdictConfig
import com.ryan.dronerelay.pilot.plan3d.VerdictMonitor
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import com.ryan.dronerelay.pilot.plan3d.twinContactDistanceM
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * FIX 7a (t_bd5a3add, smoke21 seed 5000): the crash verdict must be the twin's physical
 * DRONE_CONTACT_M sphere — EUCLIDEAN point->true-AABB-surface distance <= 0.65 — measured by the
 * SAME function the GT monitor uses ([twinContactDistanceM] -> margin-0 minBoxClearance).
 *
 * LIVE EVIDENCE: smoke21_m115_seed5000 verdict=crashed while the GT monitor said CLEAN
 * (gt_min 0.755, gt_viol 0, min_clr 0.81). The runner's per-face inflated AABB ("point within
 * 0.65 of EVERY face plane => inside the inflated box") is STRICTER than the twin near corners:
 * a point 0.60 m north-past and 0.55 m east-past the pole corner is inflated-inside (false crash)
 * while its true Euclidean surface distance is hypot(0.60,0.55) = 0.81 m > 0.65 (twin: no contact).
 *
 * These pins hold BEFORE and AFTER the runner wiring change: the shared function and the monitor
 * contract (clearance <= 0 => crash) are pinned together so the two sides cannot diverge again.
 */
class Plan3dVerdictGeometryTest {

    private companion object {
        const val CONTACT_M = 0.65f
        /** The seed-5000 culprit: 0.12 x 0.12 x 5.0 m pole at (1.80, 1.24), alt span 2.2..7.2 AGL. */
        val POLE = listOf(Box(1.80f, 1.24f, -4.7f, 0.12f, 0.12f, 5.0f))
    }

    private fun mon() = VerdictMonitor(VerdictConfig()).apply { start(0L, 0f, 0f, 10f, 0f) }

    /**
     * T2a — diagonal corner point: 0.60 north of nMax and 0.55 east of eMax (faces 1.86/1.30),
     * mid-altitude. Euclidean surface distance hypot(0.60, 0.55) = 0.814 > 0.65 => NOT a crash.
     * The old per-face inflated AABB called this inside (gap 0 on every face) — smoke21's false crash.
     */
    @Test fun cornerDiagonalPoint060055IsNotACrash() {
        val n = 1.86f + 0.60f
        val e = 1.30f + 0.55f
        val d = -4.7f
        val euclid = minBoxClearance(n, e, d, POLE, 0f)
        assertEquals("Euclidean surface distance must be hypot(0.60,0.55)=0.814", 0.814f, euclid, 1e-3f)
        // the shared verdict function: distance - contact > 0 => NOT contact (<= 0 would be a crash)
        assertTrue("twinContactDistanceM must stay > 0 (no crash): got ${twinContactDistanceM(n, e, d, POLE, CONTACT_M)}",
            twinContactDistanceM(n, e, d, POLE, CONTACT_M) > 0f)
        assertEquals(0.814f - CONTACT_M, twinContactDistanceM(n, e, d, POLE, CONTACT_M), 1e-3f)
        // the monitor fed the shared value must NOT fire crashed at this pose
        val hit = mon().tick(1_000, Behavior.CRUISE, 4.7f, n, e, twinContactDistanceM(n, e, d, POLE, CONTACT_M))
        assertNull("corner point 0.81 m Euclidean off the pole must not be a crash", hit)
        // ...while the OLD inflated-AABB rule DID call it contact (documents the divergence):
        assertTrue("precondition: per-face inflated AABB still reads this as inside (the false-crash source)",
            minBoxClearance(n, e, d, POLE, CONTACT_M) <= 0f)
    }

    /**
     * T2b — straight-off-face point: 0.60 m east of the east face (e = 1.30 + 0.60), dead level
     * in n and vertically inside the span => Euclidean surface distance 0.60 <= 0.65 => CRASH.
     */
    @Test fun faceNormalPoint060OffFaceIsACrash() {
        val n = 1.80f
        val e = 1.30f + 0.60f
        val d = -4.7f
        val euclid = minBoxClearance(n, e, d, POLE, 0f)
        assertEquals("Euclidean surface distance must be 0.600", 0.600f, euclid, 1e-3f)
        assertTrue("twinContactDistanceM must be <= 0 (contact): twin sphere 0.65 swallows a 0.60 gap",
            twinContactDistanceM(n, e, d, POLE, CONTACT_M) <= 0f)
        val hit = mon().tick(1_000, Behavior.CRUISE, 4.7f, n, e, twinContactDistanceM(n, e, d, POLE, CONTACT_M))
        assertEquals("a point 0.60 m straight off a face must be a crash", EvalVerdict.CRASHED, hit?.verdict)
        assertEquals("box_contact", hit?.reason)
    }

    /** Verdict and GT monitor agree on every probe: same predicate through the same function. */
    @Test fun verdictAndGtMonitorAgreeOnProbeGrid() {
        for (n in floatArrayOf(1.30f, 1.60f, 1.80f, 2.00f, 2.46f)) {
            for (e in floatArrayOf(0.90f, 1.24f, 1.55f, 1.85f)) {
                for (d in floatArrayOf(-4.7f, -2.5f)) {
                    // verdict side: shared twin function consumed as monitor clearance (<=0 = crash)
                    val verdictCrash = twinContactDistanceM(n, e, d, POLE, CONTACT_M) <= 0f
                    // GT monitor side: margin-0 signed distance <= contact (gtMinOf/gtPolyline semantics)
                    val gtViolation = gtPolylineMinClearanceSignedForTest(n, e, d) <= CONTACT_M
                    assertEquals("verdict vs GT disagreement at ($n,$e,$d)", verdictCrash, gtViolation)
                    assertFalse("penetration point must be contact on both sides at ($n,$e,$d)",
                        minBoxClearance(n, e, d, POLE, 0f) < 0f && !verdictCrash)
                }
            }
        }
    }

    /** GT side of the shared predicate — same math as Plan3dEval's gtMinOf on a single point. */
    private fun gtPolylineMinClearanceSignedForTest(n: Float, e: Float, d: Float): Float =
        gtPolylineMinClearanceM(listOf(doubleArrayOf(n.toDouble(), e.toDouble(), d.toDouble())), POLE).toFloat()

    /** The spawn tripwire uses the SAME twin-sphere semantics (Plan3dSanity wiring). */
    @Test fun spawnTripwireUsesTwinSphere() {
        // corner pose from T2a: twin sphere clear => spawn valid on the clearance clause (b side)
        val n = 1.86f + 0.60f
        val e = 1.30f + 0.55f
        val clr = twinContactDistanceM(n, e, POLE.first().down, POLE, CONTACT_M)
        assertTrue("spawn clearance at the corner pose must be twin-sphere clear (got $clr)", clr > 0f)
        assertNull(spawnInvalidReason(n, e, 4.7f, doubleArrayOf(n.toDouble(), e.toDouble(), 4.7), clr))
        // face pose from T2b: inside the sphere => spawn_invalid
        val clr2 = twinContactDistanceM(1.80f, 1.90f, -4.7f, POLE, CONTACT_M)
        assertTrue(spawnInvalidReason(1.80f, 1.90f, 4.7f, null, clr2) != null)
    }
}
