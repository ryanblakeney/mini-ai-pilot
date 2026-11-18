package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 16b (t_bd5a3add eval_full5 thin seeds 6000/6001/6002, PLAN3D_C_FORENSICS.md): pins the
 * RUNNER ALTITUDE CEILING — the exact mirror of FIX 9's floor (Plan3dAltFloorTest). The thin
 * seeds slowly climbed 5.2 -> beyond 9 m AGL while cruising and were lost at the AGL fence band
 * [0.5, 9] (fence_alt); above 8.0 m AGL the runner rewrites any ascending command into a
 * gentle descent until the pose is back at or below 7.55 m. Pins mirror applyAltFloor's tests:
 * engage/disengage hysteresis, ascent rewritten, stronger descent preserved, no-op in band.
 */
class Plan3dAltCeilingTest {

    private fun alt(x: Float) = x

    @Test fun normalAltitudePassesThroughUntouched() {
        val cmd = VelCmd(0.4f, 0.1f, -0.3f, 25f)    // legal climb at cruise alt
        val (c, active) = applyAltCeiling(cmd, alt(4.7f), ceilActive = false)
        assertSame(cmd, c); assertFalse(active)
    }

    @Test fun exactlyAtCeilDoesNotEngage() {
        val cmd = VelCmd(0.4f, 0f, -0.4f, 0f)
        val (c, active) = applyAltCeiling(cmd, alt(8.0f), ceilActive = false)
        assertFalse(active)                          // engaged is strictly ABOVE 8.0 m AGL
        assertSame(cmd, c)
    }

    @Test fun aboveCeilEngagesAndRewritesAscentToGentleDescent() {
        val (c, active) = applyAltCeiling(VelCmd(0.4f, 0.1f, -0.35f, 0f), alt(8.01f), ceilActive = false)
        assertTrue(active)
        assertEquals(0.25f, c.down, 1e-6f)           // climb (-) became gentle descent (+)
        assertEquals(0.4f, c.fwd, 1e-6f)             // horizontal authority untouched
        assertEquals(0.1f, c.right, 1e-6f)
    }

    @Test fun engagedKeepsStrongerPlannerDescent() {
        val (c, active) = applyAltCeiling(VelCmd(0f, 0f, 0.4f, 0f), alt(7.8f), ceilActive = true)
        assertTrue(active)
        assertEquals(0.4f, c.down, 1e-6f)            // planner's stronger descent preserved
    }

    @Test fun engagedInBandStillRewritesLevelFlightToDescent() {
        val (c, active) = applyAltCeiling(VelCmd.ZERO, alt(7.80f), ceilActive = true)
        assertTrue(active)                           // hysteresis: above band hi, stays engaged
        assertEquals(0.25f, c.down, 1e-6f)           // hover would linger up high — forced gentle descent
    }

    @Test fun bandReentryReleasesCeiling() {
        val cmd = VelCmd(0.5f, 0f, -0.4f, 0f)
        val (c, active) = applyAltCeiling(cmd, alt(7.55f), ceilActive = true)
        assertFalse(active)                          // release at the band's UPPER edge (<= 7.55)
        assertSame(cmd, c)                           // planner freedom restored immediately
    }

    @Test fun belowBandTopNeverLocksCeilingOn() {
        val (c, active) = applyAltCeiling(VelCmd(0f, 0f, -0.2f, 0f), alt(7.2f), ceilActive = true)
        assertFalse(active)                          // undershoot must release, not force endless descent
        assertEquals(-0.2f, c.down, 1e-6f)
    }
}
