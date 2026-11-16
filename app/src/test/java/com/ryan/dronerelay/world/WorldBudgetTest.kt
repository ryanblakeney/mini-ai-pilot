package com.ryan.dronerelay.world

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * WorldBudget watchdog rules (APPVIZ_DESIGN decision 7) with a synthetic sample generator:
 * median render > 5 ms over >= 30 samples, thermal >= MODERATE, battery < 20 %, pilot slip > 500 ms.
 */
class WorldBudgetTest {

    /** Synthetic generator: `n` frame times around `base` ms, plus a few outliers. */
    private fun feedSamples(
        b: WorldBudget,
        n: Int,
        base: Double,
        outliers: List<Double> = emptyList(),
        batteryPct: Int? = null,
        thermal: ThermalLevel? = null,
        slip: Long? = null
    ) {
        repeat(n) { i -> b.note(base + (i % 3) * 0.05, batteryPct, thermal, slip) }
        outliers.forEach { b.note(it, batteryPct, thermal, slip) }
    }

    @Test fun healthyStreamDoesNotTrip() {
        val b = WorldBudget()
        feedSamples(b, 60, 3.2, outliers = listOf(30.0, 30.0), batteryPct = 55, thermal = ThermalLevel.SLIGHT, slip = 40)
        assertNull("outliers must not drag the median over the line", b.shouldTrip())
    }

    @Test fun needsAtLeast30SamplesBeforeMedianRule() {
        val b = WorldBudget()
        feedSamples(b, 29, 9.0)
        assertNull("29 slow samples are not enough evidence", b.shouldTrip())
        b.note(9.0)
        val trip = b.shouldTrip()
        assertEquals(true, trip?.first)
        assertTrue("reason names the render budget: $trip", trip!!.second.startsWith("render budget"))
    }

    @Test fun medianExactlyAtThresholdDoesNotTrip() {
        val b = WorldBudget()
        repeat(30) { b.note(5.0) }
        assertNull("strictly greater than 5.0 ms trips; == 5.0 does not", b.shouldTrip())
        val b2 = WorldBudget()
        repeat(30) { b2.note(5.0001) }
        assertTrue(b2.shouldTrip()!!.first)
    }

    @Test fun thermalModerateOrSevereTripsSlightDoesNot() {
        val b = WorldBudget()
        feedSamples(b, 40, 2.0, thermal = ThermalLevel.SLIGHT)
        assertNull(b.shouldTrip())
        b.note(2.0, thermalLevel = ThermalLevel.MODERATE)
        assertTrue(b.shouldTrip()!!.second.startsWith("thermal"))
        b.reset()
        b.note(2.0, thermalLevel = ThermalLevel.SEVERE)
        assertTrue(b.shouldTrip()!!.second.startsWith("thermal"))
    }

    @Test fun batteryBelow20TripsAt20IsFine() {
        val b = WorldBudget()
        feedSamples(b, 40, 2.0, batteryPct = 20)
        assertNull("exactly 20 % is not below 20", b.shouldTrip())
        b.note(2.0, batteryPct = 19)
        assertTrue(b.shouldTrip()!!.second.startsWith("battery"))
    }

    @Test fun pilotSlipStrictlyAbove500Trips() {
        val b = WorldBudget()
        feedSamples(b, 40, 2.0, slip = 500L)
        assertNull(b.shouldTrip())
        b.note(2.0, pilotSlipMs = 501L)
        assertTrue(b.shouldTrip()!!.second.startsWith("pilot loop"))
    }

    @Test fun windowKeepsLast60Samples() {
        val b = WorldBudget()
        feedSamples(b, 200, 9.0)          // go over capacity while slow
        assertEquals(WorldBudget.MAX_SAMPLES, b.sampleCount())
        assertTrue(b.shouldTrip()!!.first)
        feedSamples(b, 60, 1.0)           // fresh fast samples push the slow ones out
        assertNull("window holds only the last 60 samples", b.shouldTrip())
    }

    @Test fun resetClearsEverythingForToggleCycle() {
        val b = WorldBudget()
        feedSamples(b, 40, 9.0, batteryPct = 5, thermal = ThermalLevel.SEVERE, slip = 9999L)
        assertTrue(b.shouldTrip()!!.first)
        b.reset()
        assertNull(b.shouldTrip())
        assertEquals(0, b.sampleCount())
    }

    @Test fun renderBudgetOutranksOtherReasons() {
        val b = WorldBudget()
        feedSamples(b, 40, 9.0, batteryPct = 5, thermal = ThermalLevel.SEVERE, slip = 5000L)
        assertTrue("priority: render budget first", b.shouldTrip()!!.second.startsWith("render budget"))
    }
}
