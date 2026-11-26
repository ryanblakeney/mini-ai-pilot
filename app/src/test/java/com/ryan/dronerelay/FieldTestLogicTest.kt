package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** T2 leg-timing model + braking-calibration fit + T3 pass criteria, on synthetic data. */
class FieldTestLogicTest {

    // ---------------------------------------------------------------- T2 sequence timing

    @Test fun t2LegPlan() {
        val names = FieldTestLogic.T2_LEGS.map { it.name }
        assertEquals(listOf("HOLD1", "SURVEY", "HOLD2", "FWD", "STOPOUT"), names)
        assertTrue("legs fit the 30 s total budget", FieldTestLogic.T2_LEGS.sumOf { it.plannedS } <= FieldTestLogic.T2_BUDGET_S)
        // 0.5 rad/s = 28.6479 deg/s; 11 s at that rate is ~315° — Ryan's survey speed per spec (0.5 rad/s, 11 s)
        assertEquals(28.6479, FieldTestLogic.SURVEY_YAW_RATE_DEG_S.toDouble(), 1e-4)
    }

    @Test fun t2LegTolerance() {
        val ok = FieldTestLogic.t2LegsOk(mapOf(
            "HOLD1" to 2.1, "SURVEY" to 12.5, "HOLD2" to 1.9, "FWD" to 2.6, "STOPOUT" to 3.4))
        assertTrue("all within ±20%: " + ok, ok.all { it.second })
        assertTrue(FieldTestLogic.t2Pass(ok, 3.2))
        val late = FieldTestLogic.t2LegsOk(mapOf(
            "HOLD1" to 2.1, "SURVEY" to 14.0, "HOLD2" to 1.9, "FWD" to 2.6, "STOPOUT" to 3.4))
        assertTrue("survey +27% fails", late.first { it.first.name == "SURVEY" }.second.not())
        assertFalse(FieldTestLogic.t2Pass(late, 3.2))
        assertFalse("stop not reached within 4 s fails", FieldTestLogic.t2Pass(ok, 4.5))
        assertFalse("stop never reached fails", FieldTestLogic.t2Pass(ok, null))
        val missing = FieldTestLogic.t2LegsOk(mapOf("HOLD1" to 2.0))
        assertFalse(missing.all { it.second })
    }

    // ---------------------------------------------------------------- braking-calibration fit

    /** Synthetic stop: v0 = 0.8 m/s, 150 ms reaction latency, then constant 1.6 m/s² braking. */
    private fun syntheticBrake(v0: Float = 0.8f, reactS: Double = 0.15, decel: Double = 1.6): List<Pair<Long, Float>> {
        val out = mutableListOf<Pair<Long, Float>>()
        var t = 0L
        while (t <= 1500) {
            val ts = t / 1000.0
            val v = if (ts <= reactS) v0.toDouble() else maxOf(v0 - decel * (ts - reactS), 0.0)
            out.add(t to v.toFloat())
            t += 50
        }
        return out
    }

    @Test fun brakeFitRecoversReactionAndDecel() {
        val fit = FieldTestLogic.fitBrake(syntheticBrake(), 0.8f)
        assertNotNull("fit must succeed on a real decay", fit)
        fit!!
        assertEquals("reaction ≈ 0.15 s", 0.15, fit.reactionS, 0.08)
        assertEquals("t90 ≈ 0.6 s", 0.6, fit.t90S, 0.10)
        assertEquals("stopping distance ≈ 0.32 m", 0.32, fit.stopDistM, 0.10)
        assertEquals("decel ≈ 1.6 m/s²", 1.6, fit.decelMps2, 0.6)
        assertEquals("peak decel ≈ 1.6 m/s²", 1.6, fit.peakDecelMps2, 0.8)
        assertEquals(0.8, fit.v0Mps, 1e-6)
    }

    @Test fun brakeFitModelConsistency() {
        // the emitted pair must satisfy stop(v0) = REACT*v0 + v0²/(2·decel) up to the trapezoid's integration error
        val fit = FieldTestLogic.fitBrake(syntheticBrake(v0 = 0.8f, reactS = 0.2, decel = 1.2), 0.8f)!!
        val model = fit.reactionS * fit.v0Mps + fit.v0Mps * fit.v0Mps / (2.0 * fit.decelMps2)
        assertEquals("fit reproduces its own stopping-distance model", fit.stopDistM, model, 1e-6)
    }

    @Test fun brakeFitRejectsGarbage() {
        assertNull("no decay -> no fit", FieldTestLogic.fitBrake(listOf(0L to 0.8f, 100L to 0.8f, 200L to 0.8f), 0.8f))
        assertNull("too few samples", FieldTestLogic.fitBrake(listOf(0L to 0.8f, 100L to 0.1f), 0.8f))
        assertNull("v0 ~ zero", FieldTestLogic.fitBrake(syntheticBrake(), 0.0f))
    }

    // ---------------------------------------------------------------- T3 pass criteria

    @Test fun t3PassWarnFailGates() {
        val pass = FieldTestLogic.t3Evaluate(100, 95, 85, dStopM = 2.5)
        assertEquals(FieldTestLogic.T3Result.PASS, pass.result)
        assertEquals("lock below 90% fails", FieldTestLogic.T3Result.FAIL, FieldTestLogic.t3Evaluate(100, 89, 85, 2.5).result)
        assertEquals("depth below 80% fails", FieldTestLogic.T3Result.FAIL, FieldTestLogic.t3Evaluate(100, 95, 79, 2.5).result)
        val warnHi = FieldTestLogic.t3Evaluate(100, 95, 85, dStopM = 5.0)
        assertEquals(FieldTestLogic.T3Result.WARN, warnHi.result)
        assertTrue(warnHi.reasons.any { "5.0" in it })
        assertEquals(FieldTestLogic.T3Result.WARN, FieldTestLogic.t3Evaluate(100, 95, 85, dStopM = 1.4).result)
        assertEquals("never fired -> WARN with the number n/a", FieldTestLogic.T3Result.WARN, FieldTestLogic.t3Evaluate(100, 95, 85, null).result)
        assertEquals(FieldTestLogic.T3Result.FAIL, FieldTestLogic.t3Evaluate(0, 0, 0, null).result)
    }
}
