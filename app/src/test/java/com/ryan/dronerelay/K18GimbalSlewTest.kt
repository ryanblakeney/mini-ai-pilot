package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * K-18: FollowSupervisorV2 — the gimbal law (clip formula, slew <= 75 deg/s, band [-90,0]), the 3-state
 * machine (3.0 / 3.5 hysteresis + 0.5 s dwell) and the z law clip(1.5*(z_tgt - z), -1, 1). dt = 0.25 s
 * per tick exactly like the V2 twin DT.
 */
class K18GimbalSlewTest {

    @Test
    fun overheadTargetPitchesToMinus90() {
        val s = FollowSupervisorV2()
        // walker directly below at cruise altitude: atan2(1.2 - 2.134, ~0) -> ~-90, clipped in band
        val out = s.step(dHoriz = 0.0001f, zAgl = 2.134f, dt = 0.25f)
        assertEquals(-90f, out.gimbalTargetDeg, 0.01f)
    }

    @Test
    fun levelFarTargetIsSmallNegativeClip() {
        val s = FollowSupervisorV2()
        val out = s.step(dHoriz = 30f, zAgl = 2.134f, dt = 0.25f)
        assertTrue("expected a small negative pitch, got ${out.gimbalTargetDeg}", out.gimbalTargetDeg in -5f..0f)
        assertEquals(-1.78f, out.gimbalTargetDeg, 0.05f)   // deg(atan2(-0.934, 30))
    }

    @Test
    fun slewNeverExceeds75DegPerSecondAndStaysInBand() {
        val s = FollowSupervisorV2()
        var prev = 0f
        // slam the target from level to straight down: 90 deg needs >= 1.2 s at 75 deg/s
        for (i in 0 until 12) {
            val out = s.step(dHoriz = if (i == 0) 30f else 0.0001f, zAgl = 2.134f, dt = 0.25f)
            assertTrue("slew ${(abs(out.gimbalActualDeg - prev))} > 75*0.25", abs(out.gimbalActualDeg - prev) <= 75f * 0.25f + 1e-4f)
            assertTrue("band ${out.gimbalActualDeg}", out.gimbalActualDeg in -90f..0f)
            prev = out.gimbalActualDeg
        }
        assertEquals(-90f, prev, 0.01f)                    // 90 deg / 18.75 per tick = 5 ticks: reached early
        // and back up: slew toward the clip bound again, never out of band
        for (i in 0 until 12) {
            val out = s.step(dHoriz = 30f, zAgl = 2.134f, dt = 0.25f)
            assertTrue(abs(out.gimbalActualDeg - prev) <= 75f * 0.25f + 1e-4f)
            assertTrue(out.gimbalActualDeg in -90f..0f)
            prev = out.gimbalActualDeg
        }
    }

    @Test
    fun stateMachineHysteresisAndDwell() {
        val s = FollowSupervisorV2()
        // FOLLOW far away
        var out = s.step(10f, 2.134f, 0.25f)
        assertEquals(FollowSupervisorV2.State.FOLLOW, out.state)
        // d_h < 3.0 -> PIVOT on that tick (acts with the pivot z target: z_tgt 2.7 at z 1.0 -> vz capped 1.0)
        out = s.step(2.9f, 1.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.HOVER_PIVOT, out.state)
        assertEquals(1.0f, out.vz, 1e-6f)                  // clip(1.5*(2.7-1.0)) = 1.0
        // hysteresis: 3.2 keeps PIVOT
        out = s.step(3.2f, 2.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.HOVER_PIVOT, out.state)
        // d_h > 3.5 -> transition tick acts with pivot's z target (python fall-through), state = SCAN
        out = s.step(3.6f, 2.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.LEVEL_AND_SCAN, out.state)
        assertEquals(1.0f, out.vz, 1e-6f)                  // 1.5*(2.7-2.0) = 1.05 -> clipped 1.0 (pivot z_tgt on transition)
        // dwell 0.5 s: next tick still SCAN (z_tgt now cruise)
        out = s.step(3.6f, 2.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.LEVEL_AND_SCAN, out.state)
        assertEquals(0.201f, out.vz, 1e-3f)                // 1.5*(2.134-2.0)=0.201
        // second 0.25 s tick ends the dwell -> FOLLOW
        out = s.step(3.6f, 2.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.FOLLOW, out.state)
        // dropping back below 3.0 re-enters pivot (hysteresis resets)
        out = s.step(2.99f, 2.0f, 0.25f)
        assertEquals(FollowSupervisorV2.State.HOVER_PIVOT, out.state)
    }

    @Test
    fun zLawMatchesClipFormula() {
        val s = FollowSupervisorV2()
        // FOLLOW, deep: 1.5*(2.134-0.5) = 2.451 -> clipped +1.0
        assertEquals(1.0f, s.step(10f, 0.5f, 0.25f).vz, 1e-6f)
        // FOLLOW, above cruise: 1.5*(2.134-3.0) = -1.299 -> clipped -1.0
        assertEquals(-1.0f, s.step(10f, 3.0f, 0.25f).vz, 1e-6f)
        // FOLLOW, near cruise: 1.5*(2.134-2.3) = -0.249
        assertEquals(-0.249f, s.step(10f, 2.3f, 0.25f).vz, 1e-3f)
        // every vz within +-1.0
        for (z in floatArrayOf(-5f, 0f, 0.9f, 1.5f, 2.134f, 2.7f, 4.5f, 9f)) {
            val v = s.step(10f, z, 0.25f).vz
            assertTrue("vz $v out of [-1,1]", v in -1f..1f)
        }
    }
}
