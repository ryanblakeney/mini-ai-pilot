package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CopyOnWriteArrayList

/**
 * SAFE-BATT hardening (OCR review of 80ab0bb): STOP cancels an active DJI RTH ONLY on explicit stop paths;
 * every automatic path (safety release, kill switch, landing chains, link refusal) passes cancelRth=false so a
 * silent async cancel can never abort an FC-initiated low-battery RTH or a chained goHome/land. The
 * rthRequested latch closes the telemetry window between returnHome() and goingHome=true.
 * Robolectric only because Pilot constructs a main-looper Handler (same reason as K18PilotV2Test).
 */
@RunWith(RobolectricTestRunner::class)
class RthStopTest {

    private class Rig {
        val logs = CopyOnWriteArrayList<String>()
        val pilot = Pilot({ logs.add(it) }, {})
        val link = RecordingLink()

        init {
            link.onLog = { logs.add(it) }
            pilot.link = link
            pilot.tele = rthTele()
        }

        fun engage() {
            pilot.tele = rthTele()
            var result: Pair<Boolean, String>? = null
            pilot.engage { ok, msg -> result = ok to msg }
            assertNotNull(result)
            assertTrue("engage failed: ${result!!.second}", result!!.first)
            assertEquals(Mode.HOLD, pilot.mode)   // default mode after engage — do not arm V2 here
        }

        /** Keeps frames AND the telemetry stream fresh while pumping; returns when cond holds or deadline passes. */
        fun pump(deadlineMs: Long, batt: Int = 80, goingHome: Boolean = false, cond: () -> Boolean): Boolean {
            val t0 = System.currentTimeMillis()
            while (System.currentTimeMillis() - t0 < deadlineMs) {
                pilot.tele = rthTele(batt, goingHome)
                pilot.noteFrameMs(System.currentTimeMillis())
                if (cond()) return true
                Thread.sleep(20)
            }
            return cond()
        }
    }

    /** SafetyLayer RTH branch (batteryRthPct=25) fires at 20% but stays above the kill switch (battPct=15): release control, NO goHome, NO cancel. */
    @Test
    fun lowBatteryTickReleasesControlWithoutGoHome() {
        val r = Rig()
        r.engage()
        val died = r.pump(3_000, batt = 20) { !r.pilot.engaged }
        assertTrue("low battery must release control: ${r.logs}", died)
        assertEquals(Mode.MANUAL, r.pilot.mode)
        assertEquals("safety release must NEVER auto-trigger RTH", 0, r.link.goHomeCalls)
        assertEquals("safety release must NOT cancel a pilot-owned RTH", 0, r.link.cancelGoHomeCalls)
        val safetyLogs = r.logs.filter { it.contains("SAFETY") }
        assertTrue("must log the NO auto-RTH policy: $safetyLogs", r.logs.any { it.contains("NO auto-RTH") })
        assertTrue("must name the battery in the reason: $safetyLogs", r.logs.any { it.contains("battery 20%") })
    }

    /** Explicit STOP while the aircraft is on DJI RTH (telemetry says goingHome): exactly one cancel, no goHome. */
    @Test
    fun stopWithActiveRthCancelsExactlyOnce() {
        val r = Rig()
        r.engage()
        r.pilot.tele = rthTele(goingHome = true)
        r.pilot.stop("STOP pressed")
        assertEquals(1, r.link.cancelGoHomeCalls)
        assertEquals(0, r.link.goHomeCalls)
        assertEquals(Mode.MANUAL, r.pilot.mode)
    }

    /** returnHome() must chain stop WITHOUT cancelRth: an async cancel racing after goHome would abort the new RTH. */
    @Test
    fun returnHomeNeverCancelsGoHome() {
        val r = Rig()
        r.engage()
        r.pilot.returnHome()
        assertEquals(1, r.link.goHomeCalls)
        assertEquals(0, r.link.cancelGoHomeCalls)
        assertEquals(Mode.MANUAL, r.pilot.mode)
    }

    /** The rthRequested latch: STOP right after returnHome() (telemetry still goingHome=false) must still cancel exactly once. */
    @Test
    fun stopCancelsRthInTelemetryGap() {
        val r = Rig()
        r.engage()
        r.pilot.returnHome()                                        // telemetry still goingHome=false (RecordingLink never flips it)
        r.pilot.stop("STOP pressed")
        assertEquals("latch must close the telemetry window", 1, r.link.cancelGoHomeCalls)
        assertEquals(Mode.MANUAL, r.pilot.mode)
    }

    /** Kill switch is an automatic path: it must release control WITHOUT cancelling a pilot-owned active RTH. */
    @Test
    fun killSwitchNeverCancelsActiveRth() {
        val r = Rig()
        r.engage()
        r.pilot.killStopPressed = true
        val died = r.pump(3_000, goingHome = true) { !r.pilot.engaged }
        assertTrue("kill switch must stop the session: ${r.logs}", died)
        assertEquals("kill switch must NOT cancel the active RTH", 0, r.link.cancelGoHomeCalls)
        assertEquals(0, r.link.goHomeCalls)
        assertTrue(r.logs.any { it.contains("kill-switch") })
    }
}

private fun rthTele(batt: Int = 80, goingHome: Boolean = false) = Telemetry(
    System.currentTimeMillis(), "test", 0.0, 0.0, 0.0,
    41.0, -93.0, 2.1, 0.0, 0.0, 0.0, batt, 0.0, true, 14,
    goingHome = goingHome,
)
