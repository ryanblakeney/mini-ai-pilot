package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class SearchAndDetourTest {

    private fun stubTele(altM: Double = 2.134): Telemetry =
        Telemetry(1000L, "dji", 0.0, 0.0, 0.0, 32.34, -86.27, altM, 0.0, 0.0, 0.0, 80, -15.0, true, 12,
            32.34, -86.27, true, false, "Joystick", true, ultrasonicM = altM)

    private class FakePolicy(private val out: FloatArray = floatArrayOf(0.4f, 0f, 0f)) : ActionPolicy {
        override val available = true
        override fun infer(x93: FloatArray): FloatArray = out
    }

    @Test
    fun lostTargetTriggers360YawAndGimbalSweepThenExitsOnRelock() {
        val occ = OccMap()
        val sup = FollowSupervisorV2()
        val link = RecordingLink()
        val beh = FollowV2Behavior(occ, sup, FakePolicy(), { link })
        beh.onEngage(1000L)

        // First see the target to the LEFT (cx = 0.25 -> negative bearing -> spin left = -26 deg/s)
        val leftTrack = Track(1, 0, Det(0, 0.9f, 0.20f, 0.35f, 0.30f, 0.65f), 1000L, 1000L).apply { rangeM = 5.0f }
        beh.step(Observation(stubTele(), 1000L, leftTrack, null, 0f, 0f, 0f))
        assertFalse(beh.searching)

        // Now lose the target for 8 seconds (32 ticks @ 250 ms)
        var sawSearchYaw = false
        val gimbals = mutableListOf<Float>()
        var t = 1250L
        for (i in 0 until 32) {
            val cmd = beh.step(Observation(stubTele(), t, null, null, 0f, 0f, 0f))
            if (beh.searching) {
                assertEquals(0f, cmd.fwd, 1e-4f)
                assertEquals(0f, cmd.right, 1e-4f)
                assertEquals(-FollowV2Behavior.SEARCH_YAW_DEG_S, cmd.yawRate, 1e-3f)
                sawSearchYaw = true
                gimbals.add(beh.lastGimbalPitchDeg)
            }
            t += 250L
        }
        assertTrue("Expected active 360° yaw search after 2.5s unseen", sawSearchYaw)
        val gimbalSpan = (gimbals.maxOrNull() ?: 0f) - (gimbals.minOrNull() ?: 0f)
        assertTrue("Expected wide gimbal vertical sweep (>= 25 deg), got $gimbalSpan", gimbalSpan >= 25f)
        assertFalse("Should not give up before 20s", beh.finished)

        // Re-lock immediately exits search
        beh.step(Observation(stubTele(), t, leftTrack, null, 0f, 0f, 0f))
        assertFalse("Search should exit immediately on re-lock", beh.searching)
    }

    @Test
    fun detourPlannerCurvesLaterallyEvenWhenPolicyPushesForwardIntoBranches() {
        val vox = RollingVoxelMap()
        repeat(3) { k ->
            vox.integrateRays(0f, 0f, 2.0f, listOf(
                OccPoint(1.5f, 0.0f, 1.4f, k.toLong()),
                OccPoint(1.5f, 0.0f, 2.0f, k.toLong()),
                OccPoint(1.5f, 0.0f, 2.6f, k.toLong()),
                OccPoint(1.2f, -1.0f, 2.0f, k.toLong()),
                OccPoint(0.6f, -1.2f, 2.0f, k.toLong()),
            ))
        }
        val planner = LocalDetourPlanner()
        // Policy pushes forward at 0.55 m/s (like real flight_20261205_161410) — detour must STILL activate!
        val dtr = planner.assist(VelCmd(0.55f, 0f, 0f, 0f), vox, 0f, 0f, 0.0, 2.0f, 6.0f, true)
        assertNotNull("Detour must activate when branch is 1.5m ahead even if baseCmd.fwd=0.55", dtr)
        assertTrue("Expected lateral strafe >= 0.35 m/s, got ${dtr!!.cmd.right}", abs(dtr.cmd.right) >= 0.35f)
    }
}
