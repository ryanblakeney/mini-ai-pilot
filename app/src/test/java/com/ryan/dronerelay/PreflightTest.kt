package com.ryan.dronerelay

import com.ryan.dronerelay.Preflight.Level
import org.junit.Assert.*
import org.junit.Test

/** 0.15.2 PRE-FLIGHT: pure decisions behind the CHECKS button, the checks screen and the autopilot blockers. */
class PreflightTest {
    private fun good() = Preflight.PfInputs(linkUp = true, sats = 14, gpsLevel = 4, homeSet = true, batteryPct = 90, batteryTempC = 28f,
        compassError = false, compassCalibrating = false, calState = "", imuPreheating = false, gimbalPitch = -15.0, diags = emptyList(), diagsSeen = true)
    private fun level(i: Preflight.PfInputs, key: String) = Preflight.items(i).first { it.key == key }.level

    @Test fun allGoodIsAllClear() {
        val items = Preflight.items(good())
        assertEquals(Level.OK, Preflight.worst(items)); assertEquals("ALL CLEAR", Preflight.buttonText(items))
        assertTrue(Preflight.autopilotBlockers(items).isEmpty())
    }
    @Test fun linkDownIsOneRedLine() {
        val items = Preflight.items(good().copy(linkUp = false))
        assertEquals(1, items.size); assertEquals(Level.BAD, items[0].level)
    }
    @Test fun compassErrorIsRedAndBlocksAutopilot() {
        val items = Preflight.items(good().copy(compassError = true))
        assertEquals(Level.BAD, items.first { it.key == "compass" }.level)
        assertEquals("CHECKS: 1 RED", Preflight.buttonText(items))
        assertTrue(Preflight.autopilotBlockers(items).single().startsWith("Compass"))
    }
    @Test fun unknownReadingsAreGreyNotGreen() {
        val i = good().copy(compassError = null, imuPreheating = null, gimbalPitch = Double.NaN, diagsSeen = false)
        assertEquals(Level.UNKNOWN, level(i, "compass")); assertEquals(Level.UNKNOWN, level(i, "imu")); assertEquals(Level.UNKNOWN, level(i, "dji"))
        assertEquals("CHECKS …", Preflight.buttonText(Preflight.items(i)))
    }
    @Test fun gpsAndBatteryLevels() {
        assertEquals(Level.BAD, level(good().copy(sats = 6), "gps"))
        assertEquals(Level.WARN, level(good().copy(gpsLevel = 2), "gps"))
        assertEquals(Level.BAD, level(good().copy(batteryPct = 30), "batt"))
        assertEquals(Level.WARN, level(good().copy(batteryTempC = 9f), "batt"))
        assertEquals(Level.OK, level(good().copy(batteryTempC = Float.NaN), "batt"))
        // the gate already covers GPS / home / battery: they never double up in the autopilot blockers
        assertTrue(Preflight.autopilotBlockers(Preflight.items(good().copy(sats = 6, batteryPct = 30, homeSet = false))).isEmpty())
    }
    @Test fun djiWarningsShowDjiTextAndSeriousOnesAreRed() {
        val i = good().copy(diags = listOf(Preflight.Diag(1, "FLIGHT_CONTROLLER", "Compass interference", "Move away from metal"),
                                            Preflight.Diag(2, "CAMERA", "No SD card", "Insert an SD card")))
        val items = Preflight.items(i)
        val c = items.first { it.key == "dji:1" }; val sd = items.first { it.key == "dji:2" }
        assertEquals(Level.BAD, c.level); assertEquals("Move away from metal", c.fix)
        assertEquals(Level.WARN, sd.level); assertEquals("No SD card", sd.text)
        assertEquals(1, Preflight.autopilotBlockers(items).size)
    }
    @Test fun compassCalibrationOnlyOnTheGroundMotorsOff() {
        assertTrue(Preflight.calibrationBlockers(linkUp = true, flying = false, motorsOn = false).isEmpty())
        assertFalse(Preflight.calibrationBlockers(linkUp = true, flying = true, motorsOn = false).isEmpty())
        assertFalse(Preflight.calibrationBlockers(linkUp = true, flying = false, motorsOn = true).isEmpty())
        assertFalse(Preflight.calibrationBlockers(linkUp = false, flying = false, motorsOn = false).isEmpty())
    }
    @Test fun calibrationStepsInPlainWords() {
        assertTrue(Preflight.calText("HORIZONTAL").contains("LEVEL"))
        assertTrue(Preflight.calText("VERTICAL").contains("NOSE DOWN"))
        assertTrue(Preflight.calText("FAILED").contains("FAILED"))
        assertEquals(Level.WARN, level(good().copy(compassCalibrating = true, calState = "HORIZONTAL"), "compass"))
    }
}
