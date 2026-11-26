package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

/**
 * FIELD TEST safety core — pure JVM logic tests (no Android). Covers the hard rules:
 * RC-override revocation LATCH (rule 1), STOP semantics (rule 2), watchdog timer logic (rule 3),
 * field caps incl. the 0.8 m/s clamp (rule 4), and the gimbal verify window (rule 5).
 */
class FieldGuardTest {

    private class FakeSink(var sendOk: Boolean = true, var enableOk: Boolean = true) : FieldCommandSink {
        val sent = mutableListOf<VelCmd>()
        val logs = mutableListOf<String>()
        var disableCalls = 0
        override fun sendVel(cmd: VelCmd): Boolean { if (sendOk) sent.add(cmd); return sendOk }
        override fun enableControl(done: (Boolean, String) -> Unit) = done(enableOk, if (enableOk) "ok" else "refused")
        override fun disableControl() { disableCalls++ }
        override fun log(s: String) { logs.add(s) }
    }

    private var clock = 0L
    private val aborts = mutableListOf<AbortReason>()
    private fun guard(sink: FakeSink = FakeSink()) = FieldGuard(sink, FieldCaps(), { r, _ -> aborts.add(r) }, { clock })
    private fun guardOf(sink: FieldCommandSink) = FieldGuard(sink, FieldCaps(), { r, _ -> aborts.add(r) }, { clock })

    /** Sink whose first non-ZERO sendVel blocks until released; commands are recorded when the send COMPLETES (that is the whole point of the stall). */
    private class StallingSendSink : FieldCommandSink {
        val sent = mutableListOf<VelCmd>()
        val logs = mutableListOf<String>()
        var disableCalls = 0
        val enteredSend = CountDownLatch(1)
        val releaseSend = CountDownLatch(1)
        private var stalled = false
        override fun sendVel(cmd: VelCmd): Boolean {
            if (!stalled && cmd != VelCmd.ZERO) {
                stalled = true
                enteredSend.countDown()
                if (!releaseSend.await(10, TimeUnit.SECONDS)) throw AssertionError("sendVel was never released — gateSend does not hold the send under the revoke monitor?")
                sent.add(cmd)          // recorded on COMPLETION: a revoke ZERO that lands mid-send would sort before it
            } else sent.add(cmd)
            return true
        }
        override fun enableControl(done: (Boolean, String) -> Unit) = done(true, "ok")
        override fun disableControl() { disableCalls++ }
        override fun log(s: String) { logs.add(s) }
    }

    /** Sink whose enableControl callback is fired manually by the test (for the late-arm-callback race test). */
    private class ManualEnableSink : FieldCommandSink {
        val sent = mutableListOf<VelCmd>()
        val logs = mutableListOf<String>()
        var disableCalls = 0
        private var pendingDone: ((Boolean, String) -> Unit)? = null
        override fun sendVel(cmd: VelCmd): Boolean { sent.add(cmd); return true }
        override fun enableControl(done: (Boolean, String) -> Unit) { pendingDone = done }
        fun fireEnable(ok: Boolean, msg: String) {
            val d = pendingDone
            pendingDone = null
            if (d == null) fail("no enableControl callback pending") else d(ok, msg)
        }
        override fun disableControl() { disableCalls++ }
        override fun log(s: String) { logs.add(s) }
    }

    private fun tele(altM: Double = 1.5, batt: Int = 72) = Telemetry(
        tMs = clock, source = "test", pitch = 0.0, roll = 0.0, yaw = 0.0,
        lat = 0.0, lon = 0.0, altM = altM, velN = 0.0, velE = 0.0, velD = 0.0,
        batteryPct = batt, gimbalPitch = 0.0, flying = true, sats = 12)

    // ---------------------------------------------------------------- rule 1: RC override + latch

    @Test fun rcStickDeflectionRevokesAndLatches() {
        val sink = FakeSink()
        val g = guard(sink)
        var armed = false; g.armControl { ok, _ -> armed = ok }
        assertTrue("arm ok", armed)
        assertEquals(ArmState.ARMED, g.arm)
        g.beginCommand()
        clock += 1000
        assertFalse("tiny stick move does not revoke", g.onSticks(0f, 0.05f, 0f, 0f))
        assertEquals(ArmState.ARMED, g.arm)
        assertTrue("deflection past 8% revokes", g.onSticks(0f, 0f, 0.5f, 0f))
        assertEquals(ArmState.REVOKED, g.arm)
        assertEquals(listOf(AbortReason.RC_OVERRIDDEN), aborts)
        assertEquals("revoke sends a zero command", listOf(VelCmd.ZERO), sink.sent)
        assertTrue("revoke releases the stick stream", sink.disableCalls >= 1)
        // LATCH: every command refused, arming refused, until RE-ARM
        val r = g.gateSend(VelCmd(0.4f, 0f, 0f, 0f))
        assertEquals(ArmState.REVOKED, r.refused)
        assertNull(r.sent)
        var re = true; g.armControl { ok, _ -> re = ok }
        assertFalse("arm refused while REVOKED", re)
        assertEquals(ArmState.REVOKED, g.arm)
        assertTrue(g.reArm())
        assertEquals(ArmState.DISARMED, g.arm)
        assertFalse("reArm is idempotent (only clears a latch)", g.reArm())
        g.armControl { ok, _ -> assertTrue("arming works again after RE-ARM", ok) }
    }

    @Test fun rcOverrideOnlyWhileCommandActive() {
        val g = guard()
        var armed = false; g.armControl { ok, _ -> armed = ok }; assertTrue(armed)
        assertFalse("no command window -> a stick bump is Ryan flying, not an override", g.onSticks(0f, 0.5f, 0f, 0f))
        assertEquals(ArmState.ARMED, g.arm)
    }

    @Test fun modeChangeAfterSettleRevokes() {
        val g = guard()
        g.armControl { _, _ -> }
        g.beginCommand()
        g.onFlightMode("IOS_CONTROL")          // baseline window: not settled yet
        assertEquals(ArmState.ARMED, g.arm)
        clock += 800
        g.onFlightMode("IOS_CONTROL")          // baseline taken
        g.onFlightMode("GPS")                  // genuine mode switch mid-command
        assertEquals(ArmState.REVOKED, g.arm)
        assertEquals(listOf(AbortReason.RC_OVERRIDDEN), aborts)
    }

    // ---------------------------------------------------------------- rule 2: STOP never latches

    @Test fun stopAllDisarmsButDoesNotLatch() {
        val sink = FakeSink()
        val g = guard(sink)
        g.armControl { _, _ -> }
        g.beginCommand()
        g.gateSend(VelCmd(0.5f, 0f, 0f, 0f))
        sink.sent.clear()
        g.stopAll("test")
        assertEquals("STOP is intent, not a fault: DISARMED, not REVOKED", ArmState.DISARMED, g.arm)
        assertEquals("STOP zeroes immediately", listOf(VelCmd.ZERO), sink.sent)
        assertEquals(listOf(AbortReason.MANUAL_STOP), aborts)
        g.armControl { ok, _ -> assertTrue("can arm again straight after STOP (no RE-ARM needed)", ok) }
    }

    // ---------------------------------------------------------------- rule 3: watchdog timer logic

    @Test fun watchdogAges() {
        val g = guard()
        assertNull(g.watchdog(1000, 501, 0))          // heartbeat exactly at the limit is not yet missed
        assertEquals(AbortReason.WATCHDOG_FIRED, g.watchdog(1000, 499, 0))    // > 500 ms loop gap
        assertNull(g.watchdog(1000, 900, 700))        // video just inside the limit
        assertEquals(AbortReason.WATCHDOG_FIRED, g.watchdog(1000, 900, 751))  // video age > 750 ms
    }

    // ---------------------------------------------------------------- rule 4: hard caps

    @Test fun horizontalClampIsHard() {
        val g = guard()
        val c = g.clamp(VelCmd(2f, 0f, 0f, 30f))
        assertEquals(0.8f, c.fwd, 1e-5f)
        assertEquals("clamp must not touch yaw/throttle axes", 30f, c.yawRate, 1e-5f)
        val diag = g.clamp(VelCmd(0.6f, 0.6f, 0f, 0f))
        assertEquals(0.8f, diag.horiz, 1e-4f)
        val same = g.clamp(VelCmd(0.5f, 0f, -0.2f, 0f))
        assertEquals(VelCmd(0.5f, 0f, -0.2f, 0f), same)   // below the cap: untouched
        // gateSend clamps whatever a test generated
        val sink = FakeSink()
        val gg = guard(sink)
        gg.armControl { _, _ -> }
        gg.gateSend(VelCmd(5f, 0f, 0f, 0f))
        assertEquals(0.8f, sink.sent.last().horiz, 1e-4f)
    }

    @Test fun capsAbortAndLinkStrikes() {
        val g = guard()
        assertEquals(AbortReason.AGL_TOO_HIGH, g.capsAbort(tele(altM = 2.21)))
        assertNull(g.capsAbort(tele(altM = 2.2)))
        assertEquals(AbortReason.BATTERY_LOW, g.capsAbort(tele(batt = 24)))
        assertNull("battery exactly at the floor is fine", g.capsAbort(tele(batt = 25)))
        assertNull("unknown battery (-1) does not abort", g.capsAbort(tele(batt = -1)))
        // RTT: > 600 ms needs TWO strikes
        assertNull(g.observeLink(601))
        assertEquals(AbortReason.LINK_RTT, g.observeLink(601))
        val g2 = guard()
        assertEquals("a good sample resets the strike count", null, g2.observeLink(100))
        assertEquals("back to strike 1 after the reset", null, g2.observeLink(700))
        assertEquals("the NEXT bad sample aborts again", AbortReason.LINK_RTT, g2.observeLink(700))
    }

    @Test fun shadowModeComputesButSendsNothing() {
        val sink = FakeSink()
        val g = guard(sink)
        g.armControl { _, _ -> }
        g.shadow = true
        val r = g.gateSend(VelCmd(3f, 0f, 0f, 10f))
        assertNull("shadow mode never sends", r.sent)
        assertNotNull(r.shadow)
        assertEquals(0.8f, r.shadow!!.horiz, 1e-4f)   // clamped even in shadow (that IS what would fly)
        assertTrue("sink saw no commands", sink.sent.isEmpty())
    }

    @Test fun refusedSendAbortsAndReleases() {
        val sink = FakeSink(sendOk = false)
        val g = guard(sink)
        g.armControl { _, _ -> }
        g.beginCommand()
        val r = g.gateSend(VelCmd(0.3f, 0f, 0f, 0f))
        assertNotNull(r.refused)
        assertEquals(listOf(AbortReason.COMMAND_REFUSED), aborts)
        assertEquals(ArmState.DISARMED, g.arm)
    }

    @Test fun disarmWhileRevokedKeepsTheLatch() {
        val sink = FakeSink()
        val g = guard(sink)
        g.armControl { _, _ -> }
        g.beginCommand(); clock += 100; g.onSticks(0.9f, 0f, 0f, 0f)
        assertEquals(ArmState.REVOKED, g.arm)
        g.disarm()
        assertEquals("a routine release must never clear a revocation", ArmState.REVOKED, g.arm)
    }

    // ---------------------------------------------------------------- rule 5: gimbal verify

    @Test fun gimbalVerifyWindow() {
        val g = guard()
        assertTrue(g.gimbalVerified(-15.0))
        assertTrue(g.gimbalVerified(-13.2))     // within 2°
        assertFalse(g.gimbalVerified(-11.0))
        assertFalse(g.gimbalVerified(null))
        assertEquals(FieldGuard.GimbalCheck.PENDING, g.gimbalCheck(0, 1000, 0.0))
        assertEquals(FieldGuard.GimbalCheck.PASS, g.gimbalCheck(0, 1000, -15.0))
        assertEquals(FieldGuard.GimbalCheck.FAIL, g.gimbalCheck(0, 2001, 0.0))
    }

    @Test fun gateRefusesWhileDisarmed() {
        val g = guard()
        val r = g.gateSend(VelCmd(0.2f, 0f, 0f, 0f))
        assertEquals(ArmState.DISARMED, r.refused)
    }

    // ---------------------------------------------------------------- regression: concurrency races

    /**
     * gateSend must hold the revoke monitor across sink.sendVel: while the movement command is in flight,
     * revoke() cannot interleave, so the revocation ZERO can never be followed by a non-zero velocity.
     */
    @Test fun gateSendConcurrentWithRevokeCannotReorder() {
        val sink = StallingSendSink()
        val g = guardOf(sink)
        var armed = false; g.armControl { ok, _ -> armed = ok }
        assertTrue("arm ok", armed)
        g.beginCommand()
        var senderError: Throwable? = null
        val sender = Thread({ try { g.gateSend(VelCmd(0.5f, 0f, 0f, 0f)) } catch (e: Throwable) { senderError = e } }, "gateSend-race")
        sender.start()
        assertTrue("gateSend reached sink.sendVel", sink.enteredSend.await(10, TimeUnit.SECONDS))
        val revoker = Thread({ g.revoke(AbortReason.RC_OVERRIDDEN, "test") }, "revoke-race")
        revoker.start()
        Thread.sleep(100)                                  // give revoke time to park on the monitor
        sink.releaseSend.countDown()
        sender.join(10_000); revoker.join(10_000)
        assertFalse("gateSend thread finished", sender.isAlive)
        assertFalse("revoke thread finished", revoker.isAlive)
        assertNull("gateSend thread completed cleanly", senderError)
        assertEquals(ArmState.REVOKED, g.arm)
        // all reads after the joins: no list data races
        assertEquals("the movement command went out first", VelCmd(0.5f, 0f, 0f, 0f), sink.sent.first())
        assertEquals("the revocation ZERO must be the LAST send — never a non-zero after it", VelCmd.ZERO, sink.sent.last())
    }

    /**
     * An enableControl success callback that arrives AFTER revoke() latched REVOKED must not set ARMED:
     * the latch is kept, the stick is handed back, and the arm caller is told it failed.
     */
    @Test fun lateArmCallbackCannotClearRevokedLatch() {
        val sink = ManualEnableSink()
        val g = guardOf(sink)
        var armResult: Pair<Boolean, String>? = null
        g.armControl { ok, msg -> armResult = ok to msg }
        assertNull("enableControl callback has not fired yet", armResult)
        g.revoke(AbortReason.RC_OVERRIDDEN, "revoked mid-arm")
        assertEquals(ArmState.REVOKED, g.arm)
        val disablesBefore = sink.disableCalls
        sink.fireEnable(true, "late ok")
        assertEquals("a late arm success must NOT clear the REVOKED latch", ArmState.REVOKED, g.arm)
        assertTrue("the late callback must disable the stick it just enabled", sink.disableCalls > disablesBefore)
        assertNotNull("the arm caller got its result", armResult)
        assertFalse("the arm caller is told the arm failed", armResult!!.first)
    }
}
