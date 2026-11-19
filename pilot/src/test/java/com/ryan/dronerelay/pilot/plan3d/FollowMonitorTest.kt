package com.ryan.dronerelay.pilot.plan3d

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/** FollowMonitor is a pure tick-in/verdict-out machine — VerdictMonitorTest style (FOL1). */
class FollowMonitorTest {

    // path end at (20, 0); P0 at origin; defaults: end radius 15, window 40 s, timeout 180 s
    private fun mon(timeoutMs: Long = 180_000L) =
        FollowMonitor(timeoutMs = timeoutMs).apply { start(0L, 0f, 0f, 20f, 0f) }

    @Test fun okNeedsDoneAndWithinEndRadius() {
        val m = mon()
        assertNull(m.tick(5_000, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, false))
        assertNull(m.tick(6_000, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, true))     // done but 19 m from end
        val hit = m.tick(7_000, 4.7f, 8f, 0f, Float.POSITIVE_INFINITY, true)       // 12 m from end
        assertEquals(FollowVerdict.OK, hit?.verdict)
        assertEquals("target_done_at_end", hit!!.reason)
    }

    @Test fun crashFiresAndBeatsOkSameTick() {
        val m = mon()
        val hit = m.tick(5_000, 4.7f, 18f, 0f, 0f, true)
        assertEquals(FollowVerdict.CRASHED, hit?.verdict)
        assertEquals("box_contact", hit!!.reason)
    }

    @Test fun noProgressAfterFortySecondWindow() {
        val m = mon()
        assertNull(m.tick(1_000, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, false))
        assertNull(m.tick(40_999, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, false))   // ref needs a sample >= 40 s old
        // hovering: 40 s of window, 0 m travelled -> stuck (fires the moment a ref sample is 40 s old)
        val hit = m.tick(41_000, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, false)
        assertEquals(FollowVerdict.STUCK, hit?.verdict)
        assertEquals("no_progress", hit!!.reason)
    }

    @Test fun realTravelDefeatsNoProgress() {
        val m = mon()
        assertNull(m.tick(1_000, 4.7f, 1f, 0f, Float.POSITIVE_INFINITY, false))
        val hit = m.tick(41_000, 4.7f, 12f, 0f, Float.POSITIVE_INFINITY, false)    // 11 m travelled
        assertNull(hit)
    }

    @Test fun timeoutCountsAsStuck() {
        val m = mon()
        // keep moving so the progress rule never fires first
        assertNull(m.tick(100_000, 4.7f, 5f, 0f, Float.POSITIVE_INFINITY, false))
        assertNull(m.tick(179_000, 4.7f, 9f, 0f, Float.POSITIVE_INFINITY, false))
        val hit = m.tick(180_000, 4.7f, 9f, 0f, Float.POSITIVE_INFINITY, false)
        assertEquals(FollowVerdict.STUCK, hit?.verdict)
        assertEquals("timeout", hit!!.reason)
    }

    @Test fun fenceRangeAndAltFireLost() {
        val m = mon()
        assertEquals("fence_range", m.tick(1_000, 4.7f, 31f, 0f, Float.POSITIVE_INFINITY, false)?.reason)
        val m2 = mon()
        assertEquals("fence_alt", m2.tick(1_000, 9.5f, 1f, 0f, Float.POSITIVE_INFINITY, false)?.reason)
        val m3 = mon()
        assertEquals("fence_alt", m3.tick(1_000, 0.4f, 1f, 0f, Float.POSITIVE_INFINITY, false)?.reason)
    }

    @Test fun tickBeforeStartIsInert() {
        val m = FollowMonitor()
        assertNull(m.tick(1_000, 4.7f, 0f, 0f, 0f, true))
    }
}
