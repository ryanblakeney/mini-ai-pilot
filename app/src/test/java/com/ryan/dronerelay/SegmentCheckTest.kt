package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * 0.15.0-scale: the capture-checklist brain (pure). Criterion: >= 15 m in ONE unbroken straight run at
 * 1..4 m/s; straight = yaw within +/-10 deg of the run's running mean. Deterministic via Telemetry.tMs stamps,
 * no clock, no sleeps. 2.5 m/s at 100 ms = 0.25 m/sample -> GOOD at the 60th accumulating sample.
 */
class SegmentCheckTest {
    private fun tele(tMs: Long, vn: Double = 2.5, ve: Double = 0.0, yaw: Double = 90.0, gimbal: Double = -20.0) =
        Telemetry(tMs, "test", 0.0, 0.0, yaw, 47.0, 9.0, 5.0, vn, ve, 0.0, 80, gimbal, true, 12)

    /** 60 accumulating samples (plus the first stamp-only one) at 2.5 m/s = exactly 15.0 m. */
    private fun runStraight(c: SegmentCheck, samples: Int, t0: Long = 0L, stepMs: Long = 100, yaw: (Int) -> Double = { 90.0 }): String? {
        var info: String? = null
        for (i in 0..samples) { val r = c.feed(tele(t0 + i * stepMs, yaw = yaw(i))); if (r != null) info = info ?: r }
        return info
    }

    @Test fun straightRunBecomesGoodExactlyOnceWithEventInfo() {
        val c = SegmentCheck()
        assertNull(c.feed(tele(0)))                                  // first sample only stamps the clock
        assertFalse(c.good)
        var fired = 0; var firstInfo = ""
        for (i in 1..60) c.feed(tele(i * 100L))?.let { fired++; if (fired == 1) firstInfo = it }
        assertTrue(c.good)
        assertEquals(1, fired)                                      // fires EXACTLY once
        assertEquals(15.0, c.straightM, 1e-9)
        assertEquals(15.0, c.distanceM, 1e-6)
        assertEquals(2.5, c.speedMs, 1e-9)
        assertEquals(-20.0, c.tiltDeg, 1e-9)
        assertTrue(firstInfo, firstInfo.startsWith("Segment 1 dist=15.0 avg_speed=2.5"))
    }

    @Test fun editableNameAppearsInEventInfo() {
        val c = SegmentCheck().apply { segmentName = "farm north" }
        val info = runStraight(c, 60)
        assertNotNull(info)
        assertTrue(info!!, info.startsWith("farm north dist=15.0 avg_speed=2.5"))
    }

    @Test fun wobbleBeyond10DegResetsRunAccumulation() {
        val c = SegmentCheck()
        runStraight(c, 40)                                           // 10.0 m accumulated, not yet good
        assertEquals(10.0, c.straightM, 1e-6)
        assertNull(c.feed(tele(41 * 100L, yaw = 106.0)))             // +16 deg vs the 90 deg mean: run broken
        assertEquals(0.0, c.straightM, 1e-9)
        assertFalse(c.good); assertEquals(1, c.breaks)
        // total distance keeps counting even though the run was broken
        assertTrue(c.distanceM > 10.0)
        // straight again: fresh 15 m needed from scratch (continuous stamps, no gaps): the old 10 m did not survive
        for (i in 42..100) assertNull(c.feed(tele(i * 100L)))        // 59 accumulating samples = 14.75 m
        assertNotNull(c.feed(tele(101 * 100L)))                      // the 60th fresh sample reaches 15 m again
        assertTrue(c.good)
    }

    @Test fun yawWithinToleranceStillAccumulates() {
        val c = SegmentCheck()
        var i = 0
        while (i <= 60) { c.feed(tele(i * 100L, yaw = 90.0 + if (i % 2 == 0) 5.0 else -5.0)); i++ }
        assertTrue(c.good)                                           // +/-5 deg wobble stays inside +/-10 of the mean
    }

    @Test fun tooSlowNeverGood() {
        val c = SegmentCheck()
        for (i in 0..300) assertNull(c.feed(tele(i * 100L, vn = 0.5)))  // 0.5 m/s for 30 s = 15 m of travel
        assertFalse(c.good)
        assertEquals(0.0, c.straightM, 1e-9)
    }

    @Test fun tooFastNeverGood() {
        val c = SegmentCheck()
        for (i in 0..300) assertNull(c.feed(tele(i * 100L, vn = 5.0)))
        assertFalse(c.good)
    }

    @Test fun speedExcursionMidRunResetsRun() {
        val c = SegmentCheck()
        runStraight(c, 40)                                           // 10 m straight
        assertNull(c.feed(tele(41 * 100L, vn = 0.2)))                // brief slow-down: run broken, distance still counted
        assertEquals(0.0, c.straightM, 1e-9)
        assertFalse(c.good)
    }

    @Test fun newSegmentResetsCountersAndReArmsGood() {
        val c = SegmentCheck()
        runStraight(c, 60)
        assertTrue(c.good)
        c.newSegment()
        assertFalse(c.good)
        assertEquals(0.0, c.distanceM, 1e-9)
        assertEquals(0.0, c.straightM, 1e-9)
        assertTrue(c.speedMs.isNaN())
        assertNotNull(runStraight(c, 60, t0 = 10_000L))              // can be earned again (clock restarts cleanly)
        assertTrue(c.good)
    }

    @Test fun bigDtJumpNotIntegratedAndBreaksRun() {
        val c = SegmentCheck()
        runStraight(c, 40)                                           // 10 m
        assertNull(c.feed(tele(41 * 100L + 30_000)))                 // 30 s gap: NOT integrated (dt cap 1 s)
        assertEquals(10.0, c.distanceM, 1e-6)                        // exactly unchanged
        assertEquals(0.0, c.straightM, 1e-9)                         // and the run is broken
        assertFalse(c.good)
    }

    @Test fun distanceIntegratesHeadingSpeedOnly() {
        val c = SegmentCheck()
        c.feed(tele(0, vn = 3.0, ve = 4.0))                          // 5 m/s (over the 4 gate): counted in distanceM, run resets
        c.feed(tele(100, vn = 3.0, ve = 4.0))
        assertEquals(0.5, c.distanceM, 1e-9)                         // 5 m/s * 0.1 s
        assertEquals(5.0, c.speedMs, 1e-9)
        assertEquals(0.0, c.straightM, 1e-9)
    }
}
