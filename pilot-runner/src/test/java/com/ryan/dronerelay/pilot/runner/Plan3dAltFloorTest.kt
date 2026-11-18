package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 9 (t_bd5a3add smoke23 seed5000/5001, PLAN-3D round 8): pins the RUNNER ALTITUDE FLOOR —
 * below 4.0 m AGL the runner clamps any descending command and commands a gentle climb until the
 * pose is back in the 4.55..4.85 m band; above that the planner keeps full vertical freedom
 * (wall overfly to 7.2 m AGL stays legal). Live defect: the smoke23 seeds sagged 5.25 -> 3.64 m
 * during the spawn stall while the pre-loop regulator no longer ran.
 */
class Plan3dAltFloorTest {

    private fun alt(x: Float) = x

    @Test fun normalAltitudePassesThroughUntouched() {
        val cmd = VelCmd(0.4f, 0.1f, 0.3f, 25f)     // legal descend at cruise alt
        val (c, active) = applyAltFloor(cmd, alt(4.7f), floorActive = false)
        assertSame(cmd, c); assertFalse(active)
    }

    @Test fun belowFourMetresEngagesAndClampsDescendToGentleClimb() {
        val (c, active) = applyAltFloor(VelCmd(0.4f, 0.1f, 0.35f, 0f), alt(3.99f), floorActive = false)
        assertTrue(active)
        assertEquals(-0.25f, c.down, 1e-6f)         // descend (+) became gentle climb (-)
        assertEquals(0.4f, c.fwd, 1e-6f)            // horizontal authority untouched
        assertEquals(0.1f, c.right, 1e-6f)
    }

    @Test fun engagedKeepsStrongerPlannerClimb() {
        val (c, active) = applyAltFloor(VelCmd(0f, 0f, -0.4f, 0f), alt(4.2f), floorActive = true)
        assertTrue(active)
        assertEquals(-0.4f, c.down, 1e-6f)          // planner's stronger climb preserved
    }

    @Test fun engagedAt40To455StillClampsLevelFlightToClimb() {
        val (c, active) = applyAltFloor(VelCmd.ZERO, alt(4.30f), floorActive = true)
        assertTrue(active)                          // hysteresis: below band lo, stays engaged
        assertEquals(-0.25f, c.down, 1e-6f)         // hover would keep sinking — forced gentle climb
    }

    @Test fun bandReentryReleasesFloor() {
        val cmd = VelCmd(0.5f, 0f, -0.4f, 0f)
        val (c, active) = applyAltFloor(cmd, alt(4.55f), floorActive = true)
        assertFalse(active)
        assertSame(cmd, c)                          // planner freedom restored immediately
    }

    @Test fun overshootAboveBandTopNeverLocksFloorOn() {
        val (c, active) = applyAltFloor(VelCmd(0f, 0f, 0.2f, 0f), alt(5.1f), floorActive = true)
        assertFalse(active)                         // > 4.85 must release, not force endless climb
        assertEquals(0.2f, c.down, 1e-6f)
    }

    @Test fun exactlyAtFloorBoundaryDoesNotEngage() {
        val cmd = VelCmd(0.4f, 0f, 0.4f, 0f)
        val (c, active) = applyAltFloor(cmd, alt(4.0f), floorActive = false)
        assertFalse(active)                         // engaged is strictly BELOW 4.0 m AGL
        assertSame(cmd, c)
    }
}
