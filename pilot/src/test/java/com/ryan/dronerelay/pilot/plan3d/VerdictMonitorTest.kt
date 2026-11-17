package com.ryan.dronerelay.pilot.plan3d

import com.ryan.dronerelay.pilot.plan.Behavior
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/** VerdictMonitor is a pure tick-in/verdict-out machine — no sockets, injected times. */
class VerdictMonitorTest {

    private val cfg = VerdictConfig()
    private fun mon() = VerdictMonitor(cfg).apply { start(0L, 0f, 0f, 10f, 0f) }

    @Test fun arrivedFiresOnArriveBehavior() {
        val m = mon()
        assertNull(m.tick(1_000, Behavior.CRUISE, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY))
        val hit = m.tick(2_000, Behavior.ARRIVE, 4.7f, 9.5f, 0f, Float.POSITIVE_INFINITY)
        assertEquals(EvalVerdict.ARRIVED, hit?.verdict)
    }

    @Test fun crashFiresWhenExpandedClearanceNonPositive() {
        val m = mon()
        assertNull(m.tick(1_000, Behavior.CRUISE, 4.7f, 0f, 0f, 0.2f))
        val hit = m.tick(2_000, Behavior.CRUISE, 4.7f, 0f, 0f, 0f)
        assertEquals(EvalVerdict.CRASHED, hit?.verdict)
        assertEquals("box_contact", hit!!.reason)
    }

    @Test fun stuckNeedsTwelveContinuousSeconds() {
        val m = mon()
        m.tick(1_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        m.tick(6_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        assertNull(m.tick(12_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY))   // 11 s
        // a CRUISE tick breaks the streak
        m.tick(12_500, Behavior.CRUISE, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        m.tick(13_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        assertNull(m.tick(20_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY))    // 7 s only
        val hit = m.tick(26_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)      // 13 s
        assertEquals(EvalVerdict.STUCK, hit?.verdict)
        assertEquals("stuck_12s", hit!!.reason)
    }

    @Test fun noProgressRuleAfterTwentySecondsOfFlight() {
        val m = mon()
        // hover at n=1 the whole time: goal distance stays 9.0 m, <0.5 m gained over 25 s
        assertNull(m.tick(5_000, Behavior.CRUISE, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY))
        assertNull(m.tick(21_000, Behavior.CRUISE, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY))   // >20 s but ref@-4s only
        val hit = m.tick(30_000, Behavior.CRUISE, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        assertEquals(EvalVerdict.STUCK, hit?.verdict)
        assertEquals("no_progress", hit!!.reason)
    }

    @Test fun realProgressDefeatsNoProgressRule() {
        val m = mon()
        assertNull(m.tick(1_000, Behavior.CRUISE, 4.7f, 0f, 0f, Float.POSITIVE_INFINITY))    // dist 10
        val hit = m.tick(26_000, Behavior.CRUISE, 4.7f, 8f, 0f, Float.POSITIVE_INFINITY)     // dist 2 at ref time
        assertNull(hit)                                                                       // 8 m gained >= 0.5
    }

    @Test fun timeoutCountsAsStuckAt180s() {
        val m = mon()
        // advancing fast toward the goal so the progress rule does not fire first
        assertNull(m.tick(100_000L, Behavior.CRUISE, 4.7f, 5f, 0f, Float.POSITIVE_INFINITY))
        assertNull(m.tick(179_000L, Behavior.CRUISE, 4.7f, 9f, 0f, Float.POSITIVE_INFINITY))
        val hit = m.tick(180_000L, Behavior.CRUISE, 4.7f, 9.5f, 0f, Float.POSITIVE_INFINITY)
        assertEquals(EvalVerdict.STUCK, hit?.verdict)
        assertEquals("timeout", hit!!.reason)
    }

    @Test fun fenceRangeAndAltBandFireLost() {
        val m = mon()
        assertEquals(EvalVerdict.LOST, m.tick(1_000, Behavior.CRUISE, 4.7f, 31f, 0f, Float.POSITIVE_INFINITY)?.verdict)
        val m2 = mon()
        val h = m2.tick(1_000, Behavior.CRUISE, 9.5f, 1f, 0f, Float.POSITIVE_INFINITY)
        assertEquals(EvalVerdict.LOST, h?.verdict)
        assertEquals("fence_alt", h!!.reason)
        val m3 = mon()
        assertEquals("fence_alt", m3.tick(1_000, Behavior.CRUISE, 0.4f, 1f, 0f, Float.POSITIVE_INFINITY)?.reason)
    }

    @Test fun crashBeatsStuckWhenBothWouldFireSameTick() {
        val m = VerdictMonitor(VerdictConfig(stuckS = 0L)).apply { start(0L, 0f, 0f, 10f, 0f) }
        // behavior STUCK at tick 0 registers firstStuck; next tick both conditions true
        m.tick(1_000, Behavior.STUCK, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY)
        val hit = m.tick(2_000, Behavior.STUCK, 4.7f, 1f, 0f, -0.1f)
        assertEquals(EvalVerdict.CRASHED, hit?.verdict)   // doc order: arrived, crashed, stuck
    }

    @Test fun arriveBeatsCrashSameTick() {
        val m = mon()
        val hit = m.tick(1_000, Behavior.ARRIVE, 4.7f, 9.9f, 0f, -1f)
        assertEquals(EvalVerdict.ARRIVED, hit?.verdict)
    }
}
