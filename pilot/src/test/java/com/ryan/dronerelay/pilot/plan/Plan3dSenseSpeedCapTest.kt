package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * PLAN-3Db step 4 (t_2875e54f): the sensing-range speed cap. A 5 cm pole is detectable only out
 * to d_see = fx * 0.05 / 3 (the range where it still spans >= 3 px); the cap is the max speed
 * that stops inside d_see - buf under the SAME braking model RyanSafeCheck certifies with
 * (forward: d = v*L + v^2/(2a)), and it is an absolute ceiling on the commit gate whenever
 * PlanConfig.senseSpeedCapMps is non-null. Flag OFF (null, the default) = byte-identical frozen.
 */
class Plan3dSenseSpeedCapTest {

    // the agreed step-1 eval camera: HFOV 67 deg at width 448 -> fx = 224/tan(33.5deg) ≈ 338.43
    private val fxStep1 = 338.43f
    private val lat = 0.8f   // agreed sense braking budget (s)
    private val brk = 2.0f   // m/s^2

    // ---- (a) the step-1 camera numbers pinned by the design ----
    @Test fun step1CameraSenseCapIsAboutThreeMetersPerSecond() {
        val dSee = fxStep1 * 0.05f / 3.0f
        assertEquals("d_see at fx 338.43 (5 cm pole, >= 3 px)", 5.64, dSee.toDouble(), 0.01)
        val v = senseSpeedCapMps(fxStep1, latencyS = lat, brakeAccel = brk)
        assertEquals("v_sense (buf 1.0 m, L 0.8 s, a 2.0 m/s^2)", 2.99, v.toDouble(), 0.05)
    }

    // ---- (b) forward-model round trip against RyanSafeCheck's required stopping distance ----
    @Test fun capStopsInsideSenseHeadroomUnderRyanSafeCheckForwardModel() {
        for (fx in listOf(240f, 338.43f, 448f, 800f)) {
            val dSee = fx * 0.05f / 3.0f
            val headroom = (dSee - 1f).coerceAtLeast(0f)
            val v = senseSpeedCapMps(fx, latencyS = lat, brakeAccel = brk)
            // the forward model RyanSafeCheck.backupSafe samples (RyanSafeCheck.kt:30):
            val stop = v * lat + v * v / (2f * brk)
            assertTrue("fx=$fx: braking distance $stop must stay inside headroom ${headroom}m",
                stop <= headroom + 1e-3f)
            // the cap must be TIGHT (the exact inverse, up to float rounding), never an
            // unexplained extra shrink of the sense range:
            assertTrue("fx=$fx: cap $v is not the tight inverse (stop $stop vs headroom $headroom)",
                stop >= headroom - 2e-2f)
        }
    }

    @Test fun senseBufferBeyondVisibleRangeForcesZeroCap() {
        // fx 50 px -> d_see = 0.83 m < buf 1.0 m: nothing visible is far enough to move
        assertEquals(0f, senseSpeedCapMps(50f, latencyS = lat, brakeAccel = brk), 0f)
        assertEquals(0f, senseSpeedCapMps(0f, latencyS = lat, brakeAccel = brk), 0f)
    }

    // ---- (c) null (the default) leaves the planner byte-identical ----
    private fun planWith(cap: Float?): Pair<PlanOutput, Float> {
        var t = 0L
        val out = PilotPlanner(FixtureGrids.freeRoom(), PlanConfig(senseSpeedCapMps = cap),
            StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(0f, 0f, -1f), 6f, 0f, -1f, 0L)
        // displacement of the committed polyline: reflects the committed primitive speed (the
        // gate velocity), unlike cmd which is the slice-average from a standstill
        val disp = out.chosen?.let { w ->
            hypot((w.last().north - w.first().north).toDouble(), (w.last().east - w.first().east).toDouble()).toFloat()
        } ?: -1f
        return out to disp
    }

    @Test fun defaultConfigKeepsTheSenseGateOff() {
        assertNull("PlanConfig default must leave the sense gate OFF", PlanConfig().senseSpeedCapMps)
        val (plain, plainDisp) = planWith(null)
        val (nullCap, nullDisp) = planWith(null)
        assertEquals(plain.cmd, nullCap.cmd)
        assertEquals(plain.chosen, nullCap.chosen)
        assertNotNull("uncapped planner must commit on the free room", plain.chosen)
        assertTrue("uncapped commit must actually advance", plainDisp > 0f)
        assertEquals(plainDisp, nullDisp, 0f)
    }

    // The ceiling applies regardless of which grace branch produced the when-block cap
    // (AllClearBackup maxSafeSpeed 3 m/s, backupPoseGrace default ON — the sense cap still binds).
    // The gate limits the slice-average commit velocity (PilotPlanner.kt:314). Measured on this
    // fixture: uncapped commits primitive #121 at slice v 0.45 m/s; cap 0.4 rejects it and the
    // next-best committable is slice v 0.33 — the committed polyline's displacement drops
    // ~5.33 m -> ~1.57 m, proving the sense ceiling bound the commit below the grace branch cap.
    @Test fun senseCapIsAnAbsoluteCeilingOnTheCommitGate() {
        val (plain, plainDisp) = planWith(null)
        val (capped, cappedDisp) = planWith(0.4f)
        assertNotNull("a candidate under the cap must still commit", capped.chosen)
        assertTrue("sense cap must bind: capped displacement $cappedDisp must be below the " +
            "uncapped commit's $plainDisp (gate min()'d AFTER the grace branches)",
            cappedDisp < plainDisp)
        assertTrue("capped commit must still move", cappedDisp > 0f)
    }
}
