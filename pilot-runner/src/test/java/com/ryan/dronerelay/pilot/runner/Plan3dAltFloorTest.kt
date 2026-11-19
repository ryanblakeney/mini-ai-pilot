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

    /**
     * FOL-1 FIX 2 (t_fol1 smoke seed5000: the -0.25 climb sits UNDER the twin's sub-0.35 m/s
     * dead zone and never actuated — the drone slid to 3.3 m AGL). The FOLLOW runner passes
     * climbDown = -0.45 (above the dead zone, FIX-11b lesson) and engageAglM = 4.25 (engages
     * BEFORE the sink reaches 4.0); band release stays 4.55. Pinned here: the -0.45 clamp,
     * the earlier engage threshold, and that the 4.25 engage is strictly-below like the default.
     */
    @Test fun followFloorParamsClampToMinus045AndEngageEarly() {
        // -0.45 clamp: a descending cmd becomes the stronger follow climb, not -0.25
        val (c, active) = applyAltFloor(VelCmd(0.4f, 0f, 0.2f, 0f), alt(3.9f), floorActive = false,
            climbDown = -0.45f, engageAglM = 4.25f)
        assertTrue(active)
        assertEquals(-0.45f, c.down, 1e-6f)
        assertEquals(0.4f, c.fwd, 1e-6f)
        // an already-stronger planner climb is still preserved
        val (c2, _) = applyAltFloor(VelCmd(0f, 0f, -0.6f, 0f), alt(3.9f), floorActive = true,
            climbDown = -0.45f, engageAglM = 4.25f)
        assertEquals(-0.6f, c2.down, 1e-6f)
        // early engage: 4.10 AGL would NOT engage the default 4.0 floor but DOES engage at 4.25
        val cmd41 = VelCmd(0f, 0f, 0.1f, 0f)
        val (d1, d1Active) = applyAltFloor(cmd41, alt(4.10f), floorActive = false)
        assertFalse(d1Active); assertSame(cmd41, d1)
        val (c3, active3) = applyAltFloor(VelCmd(0f, 0f, 0.1f, 0f), alt(4.10f), floorActive = false,
            climbDown = -0.45f, engageAglM = 4.25f)
        assertTrue(active3)
        assertEquals(-0.45f, c3.down, 1e-6f)
        // strictly-below, like the default: exactly 4.25 does not engage
        val (_, active4) = applyAltFloor(VelCmd(0f, 0f, 0.1f, 0f), alt(4.25f), floorActive = false,
            climbDown = -0.45f, engageAglM = 4.25f)
        assertFalse(active4)
    }
}
