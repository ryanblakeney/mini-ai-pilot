package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Test

/**
 * FIX 16a (t_bd5a3add eval_full5 seeds 5000/5031, PLAN3D_C_FORENSICS.md): pins the RUNNER
 * STALE-DEPTH-FEED HOVER GUARD — once the D (depth) feed has been absent longer than the
 * stale threshold, the 10 Hz re-send stream must HOVER (VelCmd.ZERO) instead of replaying the
 * last velocity command. Live defect: both remaining crashes show a ~20.2 s gap between the
 * last planner cycle and the verdict — D went stale, the loop kept re-sending lastCmd, and the
 * drone glided OUTSIDE planner activity into geometry at 0.65-0.69 m. Structure mirrors
 * Plan3dAltFloorTest: pure function, boundary and recovery pins.
 */
class Plan3dStaleFeedTest {

    private val fresh = VelCmd(0.4f, 0.1f, -0.2f, 0f)   // a legal cruise command

    @Test fun freshFeedPassesCommandThroughUntouched() {
        // 999 ms since the last D: inside the 1 s window — the planner's command still streams.
        assertSame(fresh, staleFeedCmd(100_000L + 999L, 100_000L, fresh))
    }

    @Test fun exactlyAtThresholdStillPassesThrough() {
        // boundary: staleness is STRICTLY greater than staleMs (same convention as simStall).
        assertSame(fresh, staleFeedCmd(100_000L + 1_000L, 100_000L, fresh))
    }

    @Test fun staleBeyondThresholdYieldsHover() {
        val out = staleFeedCmd(100_000L + 1_001L, 100_000L, fresh)
        assertSame(VelCmd.ZERO, out)
        assertEquals(0f, out.fwd, 1e-6f)
        assertEquals(0f, out.right, 1e-6f)
        assertEquals(0f, out.down, 1e-6f)
        assertEquals(0f, out.yawRate, 1e-6f)
    }

    @Test fun longOutageStaysHovering() {
        // the live crash signature: a ~20 s D outage must stream hover the whole way.
        assertSame(VelCmd.ZERO, staleFeedCmd(100_000L + 20_200L, 100_000L, fresh))
    }

    @Test fun customThresholdHonoured() {
        assertSame(VelCmd.ZERO, staleFeedCmd(10_000L + 501L, 10_000L, fresh, staleMs = 500L))
        assertSame(fresh, staleFeedCmd(10_000L + 500L, 10_000L, fresh, staleMs = 500L))
    }

    @Test fun recoveryAfterDFreshAgainPassesThrough() {
        // D goes stale (hover), a new depth frame arrives and refreshes lastDepthRecvMs,
        // the plan path updates lastCmd — the stream must resume the fresh command.
        val staleOut = staleFeedCmd(200_000L, 195_000L, fresh)
        assertSame(VelCmd.ZERO, staleOut)
        val newCmd = VelCmd(0.8f, 0f, 0f, 0f)
        assertSame(newCmd, staleFeedCmd(200_500L, 200_400L, newCmd))
    }
}
