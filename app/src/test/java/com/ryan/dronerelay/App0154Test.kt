package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** 0.15.4: thermal depth pacing + auto-advancing SCALE passes. */
class App0154Test {
    @Test fun depthSlowsStepByStepAndStopsOnlyAtCritical() {
        assertEquals(250L, DepthPacing.periodMs(0)); assertEquals(500L, DepthPacing.periodMs(1))
        assertEquals(1000L, DepthPacing.periodMs(2)); assertEquals(2500L, DepthPacing.periodMs(3))
        assertTrue(DepthPacing.periodMs(4) > 3_600_000L)
    }
    private fun tel(tMs: Long, vn: Double, yaw: Double = 0.0) = Telemetry(tMs, "t", 0.0, 0.0, yaw, 0.0, 0.0, 2.0, vn, 0.0, 0.0, 80, -15.0, true, 12,
        0.0, 0.0, true, false, "", true)
    @Test fun passesAdvanceByThemselvesAfterSlowingDown() {
        val c = SegmentCheck(autoAdvance = true)
        var t = 0L; var goods = 0
        repeat(2) {
            repeat(80) { t += 100; if (c.feed(tel(t, 2.5)) != null) goods++ }   // 8 s at 2.5 m/s = 20 m straight -> GOOD
            repeat(10) { t += 100; c.feed(tel(t, 0.2)) }                       // slow down -> next pass armed
        }
        assertEquals(2, goods); assertEquals(2, c.passCount); assertEquals("Segment 3", c.segmentName); assertFalse(c.good)
    }
    @Test fun withoutAutoAdvanceGoodStaysGood() {
        val c = SegmentCheck()
        var t = 0L
        repeat(80) { t += 100; c.feed(tel(t, 2.5)) }
        repeat(10) { t += 100; c.feed(tel(t, 0.2)) }
        assertTrue(c.good); assertEquals("Segment 1", c.segmentName)
    }

    @Test fun newSegmentButtonMovesToTheNextNumber() {
        val c = SegmentCheck()
        var t = 0L
        repeat(20) { t += 100; c.feed(tel(t, 2.0)) }          // flew ~4 m
        c.newSegment(); assertEquals("Segment 2", c.segmentName)
        c.newSegment(); assertEquals("Segment 2", c.segmentName)   // nothing flown since: no empty segments
        repeat(20) { t += 100; c.feed(tel(t, 2.0)) }
        c.newSegment(); assertEquals("Segment 3", c.segmentName)
    }
}
