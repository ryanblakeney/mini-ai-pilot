package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CopyOnWriteArrayList

/**
 * K-18 pilot integration (Robolectric only because Pilot constructs a main-looper Handler): a scripted
 * loop drives the REAL Pilot.tick thread with the v2 stack armed, a constant-action policy stub and a wall
 * in the OccMap. Assertions: everything sent is finite with fwd >= 0, the stop shield actually bit
 * (0.8 m/s cmd scaled to stop_v(2 m) = 0.730), the gimbal was commanded, the perf line logged — and each
 * kill-switch trigger tears the session down through Pilot.stop("kill-switch: ...").
 */
@RunWith(RobolectricTestRunner::class)
class K18PilotV2Test {

    private class ConstantPolicy : ActionPolicy {
        override val available = true
        @Volatile var calls = 0
        override fun infer(x93: FloatArray): FloatArray { calls++; return floatArrayOf(0.8f, 0f, 0.2f) }
    }

    /** A dead follower: model failed to load (available=false), infer would only ever return zeros. */
    private class DeadPolicy : ActionPolicy {
        override val available = false
        @Volatile var calls = 0
        override fun infer(x93: FloatArray): FloatArray { calls++; return FloatArray(3) }
    }

    private class Rig {
        val logs = CopyOnWriteArrayList<String>()
        val pilot = Pilot({ logs.add(it) }, {})
        val link = RecordingLink()
        val occ = OccMap()
        val policy = ConstantPolicy()
        var batt = 80
        val beh: FollowV2Behavior

        init {
            link.onLog = { logs.add(it) }
            pilot.link = link
            pilot.tele = tele(batt)
            occ.addCloud(listOf(OccPoint(2.0f, 0.0f, 1.5f, System.currentTimeMillis())))   // wall 2 m north
            beh = FollowV2Behavior(occ, FollowSupervisorV2(), policy, { link }, { logs.add(it) })
            pilot.armV2Pipeline(beh, occ)
        }

        fun engagePolicy() {
            pilot.tele = tele(batt)
            var result: Pair<Boolean, String>? = null
            pilot.engage { ok, msg -> result = ok to msg }
            assertNotNull(result)
            assertTrue("engage failed: ${result!!.second}", result!!.first)
            pilot.setMode(Mode.POLICY)
            assertEquals(Mode.POLICY, pilot.mode)
        }

        /** Keeps frames AND the telemetry stream fresh while pumping the loop (the real callback cadence). */
        fun pump(ms: Long, freshFrames: Boolean = true): Boolean {
            val t0 = System.currentTimeMillis()
            while (System.currentTimeMillis() - t0 < ms) {
                pilot.tele = tele(batt)                       // telemetry keeps ticking even when the camera dies
                if (freshFrames) pilot.noteFrameMs(System.currentTimeMillis())
                Thread.sleep(20)
            }
            return pilot.engaged
        }

        fun pollUntil(deadlineMs: Long, cond: () -> Boolean): Boolean {
            val t0 = System.currentTimeMillis()
            while (System.currentTimeMillis() - t0 < deadlineMs) {
                pilot.tele = tele(batt)
                if (cond()) return true
                Thread.sleep(20)
            }
            return cond()
        }
    }

    @Test
    fun v2PipelineFliesWithShieldAndGimbal() {
        val r = Rig()
        r.engagePolicy()
        assertTrue("should stay engaged while frames are fresh", r.pump(1200))
        assertTrue("policy must have been queried at ~4 Hz, got ${r.policy.calls}", r.policy.calls >= 3)
        assertTrue("commands must flow", r.link.sent.isNotEmpty())
        val stopV2 = StopShield.stopV(2.0)
        for (s in r.link.sent) {
            assertTrue("finite: $s", s.fwd.isFinite() && s.right.isFinite() && s.down.isFinite() && s.yawRate.isFinite())
            assertTrue("fwd >= 0 always, got $s", s.fwd >= 0f)
        }
        // the shield bit: the stub wants 0.8 m/s north into a wall 2 m away -> capped at stop_v(2.0) = 0.7301
        assertTrue("expected shielded sends near stop_v(2m)=$stopV2",
            r.link.sent.any { it.fwd in 0.5f..(stopV2 + 0.01f).toFloat() })
        assertTrue("gimbal must have been commanded at least once", r.link.gimbalWrites >= 1)
        assertTrue("perf/state line must appear: ${r.logs.filter { it.startsWith("v2") }}",
            r.logs.any { it.startsWith("v2 pipeline") })
        r.pilot.stop("test end")
        assertEquals(Mode.MANUAL, r.pilot.mode)
    }

    @Test
    fun staleVisionFrameTriggersKillSwitch() {
        val r = Rig()
        r.engagePolicy()
        assertTrue(r.pump(400))                                            // healthy with fresh frames
        val died = r.pollUntil(5_000) { !r.pilot.engaged }                 // then frames stop -> kill
        assertTrue("kill switch must stop the session on stale vision", died)
        assertEquals(Mode.MANUAL, r.pilot.mode)
        assertTrue("kill reason must name the vision frame: ${r.logs.filter { it.contains("kill-switch") }}",
            r.logs.any { it.contains("kill-switch: vision frame") })
    }

    @Test
    fun coastingTrackDoesNotTriggerStaleFrameKillWhileFramesStream() {
        val r = Rig()
        val staleTrackMs = System.currentTimeMillis() - 1_500L
        val coasting = Track(id = 1, cls = 0, box = Det(0, 0.8f, 0.4f, 0.3f, 0.6f, 0.7f), firstMs = staleTrackMs, lastSeenMs = staleTrackMs).apply { lostMs = 1_500L }
        r.engagePolicy()
        // Feed a coasting track alongside live frame-completion timestamps (100 ms cadence, ~10 fps):
        // must stay engaged rather than tripping >300 ms stale kill on the coasting track's old lastSeenMs.
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < 800L) {
            r.pilot.tele = tele(r.batt)
            r.pilot.onPerception(listOf(coasting), null)
            r.pilot.noteFrameMs(System.currentTimeMillis())
            Thread.sleep(90)
        }
        assertTrue("must stay engaged while live frames arrive despite coasting track: ${r.logs}", r.pilot.engaged)
        assertEquals(Mode.POLICY, r.pilot.mode)
        // Once live frames actually stop, kill switch must still trip.
        val died = r.pollUntil(5_000) { !r.pilot.engaged }
        assertTrue("kill switch must still fire when live frames actually stop", died)
        assertTrue(r.logs.any { it.contains("kill-switch: vision frame") })
    }

    @Test
    fun rcStickTriggersKillSwitch() {
        val r = Rig()
        r.engagePolicy()
        r.pilot.noteRc(0.0f, 0.0f, 0.15f, 0.0f)                           // right stick nudged past 0.10
        val died = r.pollUntil(3_000) { !r.pilot.engaged }
        assertTrue("RC takeover must stop the session", died)
        assertTrue(r.logs.any { it.contains("kill-switch: rc stick") })
    }

    @Test
    fun lowBatteryTriggersKillSwitch() {
        val r = Rig()
        r.batt = 14
        r.engagePolicy()
        val died = r.pollUntil(3_000) { !r.pilot.engaged }
        assertTrue(died)
        assertTrue(r.logs.any { it.contains("kill-switch: battery 14%") })
    }

    @Test
    fun stopButtonTriggersKillSwitch() {
        val r = Rig()
        r.engagePolicy()
        assertTrue(r.pump(200))
        r.pilot.killStopPressed = true
        val died = r.pollUntil(3_000) { !r.pilot.engaged }
        assertTrue(died)
        assertTrue(r.logs.any { it.contains("kill-switch: stop button pressed") })
    }

    /** K18-REV-A: POLICY must REFUSE to engage a dead v2 follower (model failed to load) — mode stays HOLD,
     *  the dead policy is never queried, and only hover zeros go out. */
    @Test
    fun deadV2PolicyRefusesPolicyMode() {
        val logs = CopyOnWriteArrayList<String>()
        val pilot = Pilot({ logs.add(it) }, {})
        val link = RecordingLink()
        link.onLog = { logs.add(it) }
        val occ = OccMap()
        val dead = DeadPolicy()
        pilot.link = link
        pilot.tele = tele()
        pilot.armV2Pipeline(FollowV2Behavior(occ, FollowSupervisorV2(), dead, { link }, { logs.add(it) }), occ)
        var result: Pair<Boolean, String>? = null
        pilot.engage { ok, msg -> result = ok to msg }
        assertNotNull(result)
        assertTrue("engage failed: ${result!!.second}", result!!.first)
        assertEquals(Mode.HOLD, pilot.mode)
        pilot.setMode(Mode.POLICY)                                       // the dead follower must be refused
        assertEquals("a dead (unavailable) v2 policy must never engage", Mode.HOLD, pilot.mode)
        assertTrue("refusal must be logged: $logs",
            logs.any { it.contains("POLICY refused") && it.contains("not available") })
        // keep ticking the HOLD loop: the dead policy must stay unqueried, and every sent command stays a hover.
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < 400) {
            pilot.tele = tele()
            pilot.noteFrameMs(System.currentTimeMillis())
            Thread.sleep(20)
        }
        assertEquals("dead policy infer must never be called", 0, dead.calls)
        assertTrue("hover commands must flow", link.sent.isNotEmpty())
        for (s in link.sent)
            assertTrue("only zeros may be sent while POLICY is refused, got $s",
                s.fwd == 0f && s.right == 0f && s.down == 0f && s.yawRate == 0f)
        pilot.stop("test end")
        assertEquals(Mode.MANUAL, pilot.mode)
    }
}

private fun tele(batt: Int = 80) = Telemetry(
    System.currentTimeMillis(), "test", 0.0, 0.0, 0.0,
    41.0, -93.0, 2.1, 0.0, 0.0, 0.0, batt, 0.0, true, 14,
)
