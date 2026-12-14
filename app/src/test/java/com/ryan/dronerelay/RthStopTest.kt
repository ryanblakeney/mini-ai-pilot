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

    /** An AUTOMATIC kill (battery) is not a pilot action: it must release control WITHOUT cancelling a pilot-owned active RTH.
     *  (2026-12-14 follow-up: stop-button and rc-stick kills are pilot-intent paths and DO cancel — see rcStickKillCancelsActiveRth.) */
    @Test
    fun automaticKillSwitchNeverCancelsActiveRth() {
        val r = Rig()
        r.engage()
        val died = r.pump(3_000, batt = 14, goingHome = true) { !r.pilot.engaged }
        assertTrue("kill switch must stop the session: ${r.logs}", died)
        assertEquals("automatic kill must NOT cancel the active RTH", 0, r.link.cancelGoHomeCalls)
        assertEquals(0, r.link.goHomeCalls)
        assertTrue(r.logs.any { it.contains("kill-switch") })
    }

    /** RC stick takeover is pilot intent: the kill must release control AND cancel the active RTH exactly once. */
    @Test
    fun rcStickKillCancelsActiveRth() {
        val r = Rig()
        r.engage()
        r.pump(400, goingHome = true) { false }                      // warm: fresh frames + telemetry while RTH is active
        r.pilot.noteRc(0.5f, 0f, 0f, 0f)                             // a human grabbed the radio (0.50 > 0.10 deadband)
        val died = r.pump(3_000, goingHome = true) { !r.pilot.engaged }
        assertTrue("rc kill must stop the session: ${r.logs}", died)
        assertEquals("rc takeover is pilot intent: must cancel the active RTH once", 1, r.link.cancelGoHomeCalls)
        assertEquals(0, r.link.goHomeCalls)
        assertTrue(r.logs.any { it.contains("kill-switch") })
    }

    /** One physical STOP event may fire several stop paths back-to-back: the rthCancelIssuedMs window allows exactly ONE cancel. */
    @Test
    fun doubleStopFiresOneCancel() {
        val r = Rig()
        r.engage()
        r.pilot.tele = rthTele(goingHome = true)
        r.pilot.stop("STOP pressed")
        r.pilot.stop("remote stick moved")                           // same physical event, second path inside the 1500 ms window
        assertEquals("two stop paths for one event must fire exactly one cancel", 1, r.link.cancelGoHomeCalls)
        assertTrue("suppression must be logged, never silent: ${r.logs}", r.logs.any { it.contains("already in flight") })
        assertEquals(Mode.MANUAL, r.pilot.mode)
    }

    /** Pilot-owned manual cancel (HUD Cancel-return): fires once, clears the latch, and a following STOP does not re-cancel. */
    @Test
    fun manualCancelClearsLatch() {
        val r = Rig()
        r.engage()
        r.pilot.returnHome()
        r.pilot.cancelReturnHome()
        assertEquals(1, r.link.cancelGoHomeCalls)
        r.pilot.stop("STOP pressed")                                 // latch cleared + telemetry goingHome=false: gate does not fire
        assertEquals("manual cancel must clear the rthRequested latch", 1, r.link.cancelGoHomeCalls)
    }

    /** Safety release while the aircraft is already on RTH: keep the FC RTH running (no cancel), but warn loudly on the log. */
    @Test
    fun safetyReleaseKeepsFcRth() {
        val r = Rig()
        r.engage()
        val died = r.pump(3_000, batt = 20, goingHome = true) { !r.pilot.engaged }
        assertTrue("safety must release control: ${r.logs}", died)
        assertEquals(Mode.MANUAL, r.pilot.mode)
        assertEquals("safety release must NOT cancel an active RTH", 0, r.link.cancelGoHomeCalls)
        assertEquals(0, r.link.goHomeCalls)
        assertTrue("must warn the aircraft is still returning: ${r.logs}", r.logs.any { it.contains("STILL on return-to-home") })
    }
    /** A failed cancel warning must survive everything except a fresh attempt: a duplicate stop inside the
     *  suppression window and a non-cancel stop must NOT silently erase the HUD failure warning. */
    @Test
    fun failureWarningSurvivesDuplicateAndNonCancelStops() {
        val r = Rig()
        r.engage()
        r.pilot.tele = rthTele(goingHome = true)
        r.link.cancelOk = false
        r.pilot.stop("STOP pressed")
        assertEquals(1, r.link.cancelGoHomeCalls)
        assertNotNull("failing cancel must set the warning (synchronous callback)", r.pilot.rthCancelWarning)
        r.pilot.stop("remote stick moved")                           // duplicate inside the window: no second cancel, warning stays
        assertEquals("duplicate stop must not fire a second cancel", 1, r.link.cancelGoHomeCalls)
        assertNotNull("duplicate stop must NOT clear the failure warning", r.pilot.rthCancelWarning)
        r.pilot.stop("landing", cancelRth = false)                   // non-cancel stop: warning still stands
        assertNotNull("non-cancel stop must NOT clear the failure warning", r.pilot.rthCancelWarning)
    }

    /** A FAILED cancel must NOT clear the rthRequested latch: the next STOP (after the suppression window)
     *  retries the cancel; only a SUCCESSFUL cancel clears the latch so further stops do not re-cancel. */
    @Test
    fun failedCancelIsRetriedByNextStop() {
        val r = Rig()
        r.engage()
        r.link.cancelOk = false
        r.pilot.returnHome()                                         // latch set, telemetry goingHome stays false — the telemetry-gap case
        r.pilot.stop("STOP pressed")
        assertEquals(1, r.link.cancelGoHomeCalls)
        assertNotNull("failed cancel must set the warning", r.pilot.rthCancelWarning)
        Thread.sleep(1_600)                                          // past the suppression window
        r.pilot.stop("STOP pressed")
        assertEquals("latch survived the failed cancel: retry must fire", 2, r.link.cancelGoHomeCalls)
        assertNotNull("the retry failed too: warning must still stand", r.pilot.rthCancelWarning)
        r.link.cancelOk = true
        Thread.sleep(1_600)
        r.pilot.stop("STOP pressed")
        assertEquals("third stop retries with the link fixed", 3, r.link.cancelGoHomeCalls)
        assertEquals("successful cancel must clear the warning", null, r.pilot.rthCancelWarning)
        r.pilot.stop("STOP pressed")                                 // latch cleared by the success: gate does not fire
        assertEquals(3, r.link.cancelGoHomeCalls)
    }

    /** The KillSwitch-owned classification must track evaluate()'s reason strings exactly (pilot kills cancel RTH, automatic ones don't). */
    @Test
    fun pilotIntentClassificationTracksKillReasons() {
        val now = System.currentTimeMillis()
        val rc = KillSwitch.evaluate(now, 0, 80, 0.5f, false)
        assertNotNull(rc); assertTrue("rc stick is pilot intent: $rc", KillSwitch.isPilotIntent(rc!!))
        val stop = KillSwitch.evaluate(now, 0, 80, 0f, true)
        assertEquals("stop button pressed", stop); assertTrue(KillSwitch.isPilotIntent(stop!!))
        val vision = KillSwitch.evaluate(now, 5000, 80, 0f, false)
        assertNotNull(vision); assertTrue("vision staleness is automatic: $vision", !KillSwitch.isPilotIntent(vision!!))
        val batt = KillSwitch.evaluate(now, 0, 10, 0f, false)
        assertNotNull(batt); assertTrue("battery kill is automatic: $batt", !KillSwitch.isPilotIntent(batt!!))
    }
}

private fun rthTele(batt: Int = 80, goingHome: Boolean = false) = Telemetry(
    System.currentTimeMillis(), "test", 0.0, 0.0, 0.0,
    41.0, -93.0, 2.1, 0.0, 0.0, 0.0, batt, 0.0, true, 14,
    goingHome = goingHome,
)
