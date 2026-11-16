package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Telemetry
import org.junit.Assert.assertEquals
import org.junit.Test

class RunnerStateMachineTest {
    private fun telem(flying: Boolean, alt: Double) = Telemetry(
        0L, "sim", 0.0, 0.0, 0.0, 30.395, -85.670, alt, 0.0, 0.0, 0.0,
        100, 0.0, flying, 12, homeLat = 30.395, homeLon = -85.670, homeSet = true)

    private fun machine() = RunnerStateMachine(telemGapLimitMs = 2_000, flyTimeoutMs = 40_000, landTimeoutMs = 40_000, maxRunMs = 60_000)

    @Test fun happyPathThroughFlyAndLanding() {
        val sm = machine()
        assertEquals(RunState.WAIT_TELEM, sm.state)
        sm.onTelemetry(telem(true, 5.0), 1_000)              // still WAIT_TELEM until Main engages
        sm.beginTakeoff(1_000)
        assertEquals(RunState.WAIT_FLY, sm.state)
        sm.onTelemetry(telem(true, 5.0), 1_200)
        assertEquals(RunState.FLY, sm.state)                  // flying && alt > 2
        sm.onTelemetry(telem(false, 0.0), 5_000)             // no-op outside LANDING
        sm.beginLand(5_000)
        assertEquals(RunState.LANDING, sm.state)
        sm.onTelemetry(telem(false, 0.0), 5_500)
        assertEquals(RunState.DONE, sm.state)
        assertEquals(RunEvent.NONE, sm.tick(6_000))
    }

    @Test fun lowAltitudeIsNotFlyingYet() {
        val sm = machine()
        sm.beginTakeoff(0)
        sm.onTelemetry(telem(true, 1.5), 500)                // flying but below 2 m
        assertEquals(RunState.WAIT_FLY, sm.state)
    }

    @Test fun telemetryGapFiresInFlyState() {
        val sm = machine()
        sm.beginTakeoff(0)
        sm.onTelemetry(telem(true, 5.0), 100)
        assertEquals(RunState.FLY, sm.state)
        assertEquals(RunEvent.NONE, sm.tick(100 + 2_000))
        assertEquals(RunEvent.TELEM_GAP, sm.tick(100 + 2_001))
    }

    @Test fun flyTimeoutAndLandTimeoutAndMaxTime() {
        val waiting = machine()
        waiting.beginTakeoff(0)
        repeat(10) { waiting.onTelemetry(telem(false, 0.0), (it + 1) * 1_000L) }
        waiting.onTelemetry(telem(false, 0.0), 40_000)       // keep telemetry fresh so the gap watchdog stays quiet
        assertEquals(RunEvent.NONE, waiting.tick(40_000))
        assertEquals(RunEvent.FLY_TIMEOUT, waiting.tick(40_001))

        val landing = machine()
        landing.beginTakeoff(0); landing.onTelemetry(telem(true, 5.0), 100)
        landing.beginLand(1_000)
        repeat(30) { landing.onTelemetry(telem(true, 5.0), (it + 1) * 1_000L) }   // never lands
        assertEquals(RunEvent.NONE, landing.tick(41_000))
        assertEquals(RunEvent.LAND_TIMEOUT, landing.tick(41_001))

        val quick = machine()                                 // maxRunMs = 60 s
        quick.beginTakeoff(0); quick.onTelemetry(telem(true, 5.0), 100)
        quick.onTelemetry(telem(true, 5.0), 60_000)           // fresh telem so gap does not pre-empt
        assertEquals(RunEvent.NONE, quick.tick(60_000))
        assertEquals(RunEvent.MAX_TIME, quick.tick(60_001))
    }
}
