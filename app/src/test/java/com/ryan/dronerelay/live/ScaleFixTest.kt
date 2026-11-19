package com.ryan.dronerelay.live

import com.ryan.dronerelay.Telemetry
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

/** PIVOT audit fixes (2026-11-19): measured FOV, GPS-free ground-pair scaling, FRESH/HELD/STALE scale states, ultrasonic plausibility gate. */
class ScaleFixTest {
    private val none = ParallaxProvider { _, _, _ -> emptyList() }

    private fun tele(t: Long, alt: Double = 3.0, us: Double = alt, usUsed: Boolean = true, gps: Boolean = true, velD: Double = 0.0, flying: Boolean = true): Telemetry {
        val b = LiveTestScene.tele(t, alt = alt, gimbal = -10.0, us = us, usUsed = usUsed, flying = flying)
        return b.copy(lat = if (gps) b.lat else Double.NaN, lon = if (gps) b.lon else Double.NaN, velD = velD)
    }

    /** Feeds [n] frames at 4 Hz starting at [t0]; [teleAt] gives the telemetry for each 50 ms sample. */
    private fun feed(m: LiveMapper, t0: Long, n: Int, wall: Float = 30f, teleAt: (Long) -> Telemetry): List<LiveUpdate?> {
        val ups = ArrayList<LiveUpdate?>(); var t = t0
        repeat(n) { repeat(5) { k -> m.onTelemetry(teleAt(t + k * 50L)) }; t += 250L; ups += m.onDisparity(LiveTestScene.disparity(0f, 3f, 0f, -10f, wall), t)?.first }
        return ups
    }

    // ---- fix 1: FOV
    @Test fun defaultFovIsTheMeasured67deg() { assertEquals(67.1, LiveConfig().hFovDeg, 1e-9) }

    // ---- fix 2: no GPS
    @Test fun withoutGpsTheGroundStillScales_butNothingIsMapped() {
        val m = LiveMapper(parallax = none)
        val ups = feed(m, 0L, 8) { tele(it, gps = false) }
        val last = ups.last()!!
        assertFalse("must not be blind without GPS", last.unscaled)
        assertFalse(last.positionOk)
        assertEquals("ultrasonic", last.groundSource)
        assertEquals(LiveTestScene.A, last.fit!!.a, LiveTestScene.A * 0.12f)
        assertEquals(0, m.grid.occupiedCount(2000L))                                     // no position -> no map
        assertTrue(m.framesAttitudeOnly >= 7); assertEquals(0, m.framesNoPose)
        assertNull(m.history.at(1000L)); assertNotNull(m.history.attitudeAt(1000L))
    }

    @Test fun whenGpsArrivesMappingStartsWithTheScaleAlreadyWarm() {
        val m = LiveMapper(parallax = none)
        feed(m, 0L, 6) { tele(it, gps = false) }
        val ups = feed(m, 1500L, 4) { tele(it, gps = true) }
        assertTrue(ups.last()!!.positionOk); assertFalse(ups.last()!!.unscaled)
        assertTrue(m.framesMapped > 0)
    }

    // ---- fix 3: scale states
    @Test fun stateBoundaries() {
        assertEquals(ScaleState.STALE, ScaleState.of(false, 0L, 0L))
        assertEquals(ScaleState.STALE, ScaleState.of(true, null, 0L))
        assertEquals(ScaleState.FRESH, ScaleState.of(true, 1000L, 2000L))
        assertEquals(ScaleState.HELD, ScaleState.of(true, 1000L, 2001L))
        assertEquals(ScaleState.HELD, ScaleState.of(true, 1000L, 6000L))
        assertEquals(ScaleState.STALE, ScaleState.of(true, 1000L, 6001L))
    }

    @Test fun ultrasonicLossGoesFreshThenHeldThenStale_andStaleMeansHover() {
        val m = LiveMapper(LiveConfig(takeoffGroundFallback = false), parallax = none)  // isolate: no take-off-level fallback
        val warm = feed(m, 0L, 6) { tele(it) }
        assertEquals(ScaleState.FRESH, warm.last()!!.scaleState)
        val lost = feed(m, 1500L, 28) { tele(it, usUsed = false) }                         // 7 s without any scale measurement
        val states = lost.map { it!!.scaleState }
        assertEquals(ScaleState.FRESH, states.first())
        assertTrue("HELD seen", ScaleState.HELD in states)
        assertEquals(ScaleState.STALE, states.last())
        val firstStale = states.indexOf(ScaleState.STALE); val firstHeld = states.indexOf(ScaleState.HELD)
        assertTrue(firstHeld in 1 until firstStale)
        assertTrue(lost.last()!!.unscaled)                                                 // STALE = not mapped
        val d = m.lastDecision!!; assertEquals("scale STALE: hover", d.tag); assertEquals(0f, d.wouldCmd.fwd, 0f)
        // the stage line carries the state
        assertEquals("STALE", JSONObject(lost.last()!!.stageJson()).getString("ss"))
    }

    @Test fun heldScaleReportsEveryDistanceCloser_neverFarther() {
        val m = LiveMapper(parallax = none)
        val disp = LiveTestScene.disparity(0f, 3f, 0f, -10f, 30f)
        val fit = AffineFit(LiveTestScene.A, LiveTestScene.B, 100, 0.01f, 0L)
        val a = m.metricRayFrame(0L, disp, fit); val b = m.metricRayFrame(0L, disp, fit, ScaleState.HELD_BIAS)
        var n = 0
        for (i in a.meters.indices) if (a.meters[i].isFinite()) { assertEquals(a.meters[i] * ScaleState.HELD_BIAS, b.meters[i], 1e-3f * a.meters[i]); assertTrue(b.meters[i] < a.meters[i]); n++ }
        assertTrue(n > 50)
    }

    @Test fun staleIsNotDeclaredWhileOnTheGround() {
        val m = LiveMapper(LiveConfig(takeoffGroundFallback = false), parallax = none)
        feed(m, 0L, 30) { tele(it, usUsed = false, flying = false) }
        assertNull(m.lastDecision)
    }

    // ---- fix 3b: ultrasonic plausibility gate
    @Test fun gateAcceptsSteadyAndClimbing_rejectsABushJump_acceptsANewLevelThatHolds() {
        val g = UltrasonicGate()
        assertTrue(g.accept(0L, 3.0f, 0f)); assertTrue(g.accept(100L, 3.02f, 0f))
        // climbing 1 m/s (velDown -1): +0.5 m over 0.5 s is consistent
        assertTrue(g.accept(600L, 3.52f, -1f))
        // hovering, the reading drops 1.6 m in 100 ms: a bush top, not the ground
        assertFalse(g.accept(700L, 1.9f, 0f)); assertFalse(g.accept(900L, 1.92f, 0f))
        // back over the lawn: accepted again
        assertTrue(g.accept(1000L, 3.5f, 0f))
        // a new level that HOLDS for >= 1 s is believed (flew onto a deck)
        assertFalse(g.accept(1100L, 2.4f, 0f)); assertFalse(g.accept(1600L, 2.41f, 0f)); assertTrue(g.accept(2150L, 2.4f, 0f))
        // after a 2 s gap the next reading is taken fresh
        assertTrue(g.accept(5000L, 6.0f, 0f))
        assertFalse(g.accept(5100L, Float.NaN, 0f))
    }

    @Test fun aRejectedUltrasonicFrameGivesNoGroundPairs_andDoesNotFallBackToTakeoffGround() {
        val m = LiveMapper(parallax = none)
        feed(m, 0L, 6) { tele(it) }
        // one frame (all its telemetry) over a 1.4 m bush
        val ups = feed(m, 1500L, 1) { tele(it, us = 1.6) }
        assertEquals("us_rejected", ups.single()!!.groundSource); assertEquals(0, ups.single()!!.groundPairs)
        assertTrue(m.usGate.rejected > 0)
        assertEquals(ScaleState.FRESH, ups.single()!!.scaleState)                          // the last measurement is 250 ms old: still fresh
    }
}
