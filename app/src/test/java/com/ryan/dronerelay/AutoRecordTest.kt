package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry

import org.junit.Assert.*
import org.junit.Test

/** AutoRecordState: per-flight auto recording with manual/user ownership separation (pure Kotlin, fake clock). */
class AutoRecordTest {
    private var now = 0L
    private var rec = false                       // stand-in for recorder.recording
    private val events = mutableListOf<String>()  // "start"/"stop" calls on the recorder
    private val logs = mutableListOf<String>()    // onLog lines from the state machine
    private fun sm() = AutoRecordState(
        nowMs = { now }, isRecording = { rec },
        start = { rec = true; events += "start" },
        stop = { rec = false; events += "stop" },
        onLog = { logs += it })
    private fun tele(tMs: Long, flying: Boolean) =
        Telemetry(tMs, "test", 0.0, 0.0, 0.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0.0, 90, 0.0, flying, 12)

    @Test fun takeoffStartsRecording() {
        val s = sm(); now = 1000
        s.autoRecord(tele(1000, true)); s.autoRecord(tele(2000, true))
        assertEquals(listOf("start"), events)   // started exactly once across multiple flying samples
        assertTrue(s.autoRec)
    }

    @Test fun landingStopsAfterDelay() {
        val s = sm(); now = 1000
        s.autoRecord(tele(1000, true))
        s.autoRecord(tele(2000, false))          // first ground sample arms the landing timer
        s.autoRecord(tele(3000, false))          // +1000 ms on ground: not yet
        assertEquals(listOf("start"), events)
        s.autoRecord(tele(7000, false))          // +5000 ms on ground: stop
        s.autoRecord(tele(8000, false))          // already stopped: no second stop
        assertEquals(listOf("start", "stop"), events)
        assertFalse(s.autoRec)
        assertTrue(logs.any { it.startsWith("flight recorded 6s") })   // duration logged from airSince..lastTeleTMs
    }

    @Test fun watchdogStopsOnLinkLoss() {
        val s = sm(); now = 1000
        s.autoRecord(tele(1000, true))
        now += 11_000                            // no telemetry arrives at all
        s.watchdog()
        s.watchdog()                             // already stopped: no second stop
        assertEquals(listOf("start", "stop"), events)
        assertFalse(s.autoRec)
    }

    @Test fun manualBeforeTakeoffIsUntouched() {
        val s = sm(); now = 1000
        rec = true; s.manualStarted()            // user pressed Record before takeoff
        s.autoRecord(tele(1000, true)); s.autoRecord(tele(2000, true))
        s.autoRecord(tele(3000, false)); s.autoRecord(tele(8000, false))   // lands: auto logic must not touch it
        assertEquals(emptyList<String>(), events)
        rec = false; s.manualStopped()           // user presses Record-to-stop
        s.autoRecord(tele(9000, true))           // next takeoff: auto recording now applies
        assertEquals(listOf("start"), events)
    }

    @Test fun manualStopDuringFlightResetsAuto() {
        val s = sm(); now = 1000
        s.autoRecord(tele(1000, true))           // auto start
        s.manualStopped()                        // user hits Record-to-stop mid-flight
        assertTrue(logs.any { it.contains("auto-record stopped manually") })
        s.autoRecord(tele(2000, false)); s.autoRecord(tele(8000, false))   // no auto stop fires afterwards
        assertEquals(listOf("start"), events)
        rec = false                              // the manual stop stopped the recorder
        s.autoRecord(tele(9000, true))           // next takeoff starts fresh (no stale silent state)
        assertEquals(listOf("start", "start"), events)
        assertTrue(s.autoRec)
    }

    @Test fun linkSwitchStopsAndResets() {
        val s = sm(); now = 1000
        s.autoRecord(tele(1000, true))
        s.reset()                                // link swapped: stop what we own, clear everything
        s.autoRecord(tele(2000, true))           // next link's telemetry starts a fresh recording
        assertEquals(listOf("start", "stop", "start"), events)
        assertTrue(s.autoRec)
    }
}
