package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * followStallMs / normYawErrDeg / hoverLookCmd (FOL-1b north-star rule 7, hover-and-look) —
 * pure stall + nose-tracking yaw math, pinned numerically.
 */
class FollowHoverTest {

    @Test fun stallIsWallClockDelta() {
        assertEquals(5_000L, followStallMs(10_000L, 5_000L))
        assertEquals(0L, followStallMs(7L, 7L))
    }

    @Test fun yawErrorWraparoundAtTheBack() {
        assertEquals(179f, normYawErrDeg(179f), 1e-4f)
        assertEquals(-179f, normYawErrDeg(-179f), 1e-4f)
        assertEquals(-179f, normYawErrDeg(181f), 1e-4f)      // +181 wraps the short way: -179
        assertEquals(179f, normYawErrDeg(-181f), 1e-4f)
        assertEquals(180f, normYawErrDeg(180f), 1e-4f)       // range is (-180, 180]
        assertEquals(180f, normYawErrDeg(-180f), 1e-4f)      // -180 maps to +180, never -180
        assertEquals(0f, normYawErrDeg(360f), 1e-4f)
        assertEquals(0f, normYawErrDeg(-360f), 1e-4f)
        assertEquals(0f, normYawErrDeg(0f), 0f)
    }

    @Test fun hoverCrossesTheBackTheShortWay() {
        // target at bearing -179 (nearly behind, LEFT), drone facing north: err = -179 -> CCW turn
        val c = hoverLookCmd(0f, 0f, 0f, -10f, -9.99f, 0f)
        assertEquals(-30f, c.yawRate, 1e-3f)                  // kp*179 = 214 clamped to -30
        // target ~2 deg the WRONG way around (bearing 179) vs drone at yaw -179: short way is -2 deg
        val e = normYawErrDeg(179f - (-179f))
        assertEquals(-2f, e, 1e-3f)
    }

    @Test fun facingTargetYieldsStableHover() {
        val c = hoverLookCmd(0f, 0f, 0f, 5f, 0f, -0.45f)      // target dead north, nose north
        assertEquals(0f, c.yawRate, 1e-4f)
        assertEquals(0f, c.fwd, 0f)
        assertEquals(0f, c.right, 0f)
        assertEquals(-0.45f, c.down, 0f)
    }

    @Test fun proportionalYawClampsAtMaxRate() {
        // target 90 deg east, drone facing north: kp*90 = 108 deg/s -> clamped to +30
        val c = hoverLookCmd(0f, 0f, 0f, 0f, 5f, 0f)
        assertEquals(30f, c.yawRate, 1e-3f)
        // mirrored: 90 deg west -> clamped to -30
        val m = hoverLookCmd(0f, 0f, 0f, 0f, -5f, 0f)
        assertEquals(-30f, m.yawRate, 1e-3f)
        // custom max clamp respected
        val soft = hoverLookCmd(0f, 0f, 0f, 0f, 5f, 0f, kpDpsPerDeg = 1.2f, maxYawDps = 10f)
        assertEquals(10f, soft.yawRate, 1e-3f)
    }

    @Test fun proportionalGainExact() {
        // bearing exactly 10 deg: err=10 -> yawRate = 1.2*10 = 12 deg/s, no clamp
        val c = hoverLookCmd(0f, 0f, 0f, 5f, (5f * Math.tan(Math.toRadians(10.0)).toFloat()), 0f)
        assertEquals(12f, c.yawRate, 1e-3f)
        // and the mirrored left target gives the mirrored rate (symmetry)
        val m = hoverLookCmd(0f, 0f, 0f, 5f, (-5f * Math.tan(Math.toRadians(10.0)).toFloat()), 0f)
        assertEquals(-12f, m.yawRate, 1e-3f)
    }

    @Test fun fwdAndRightAlwaysZeroDownPassesThrough() {
        for (plannerDown in listOf(0f, 0.4f, -0.45f, 0.25f)) {
            val c = hoverLookCmd(3f, -2f, 47f, -6f, 9f, plannerDown)
            assertEquals(0f, c.fwd, 0f)
            assertEquals(0f, c.right, 0f)
            assertEquals(plannerDown, c.down, 0f)             // altitude control STAYS with the planner
        }
    }
}
