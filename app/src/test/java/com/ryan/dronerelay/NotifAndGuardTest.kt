package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** 0.13.23-field: one silent in-place service notification (<= 2 posts for N uploads) and the relative obstacle guard (OFF in real flight). */
class NotifAndGuardTest {
    private val idle = AppLifecycle.State(linked = false, engaged = false, recording = false)
    private val uploading = idle.copy(uploading = true)
    private val flying = AppLifecycle.State(linked = true, engaged = true, recording = true)

    // ---------------------------------------------------------------- notification
    @Test fun nUploads_produceAtMostTwoPosts_neverAlerting() {
        val g = NotifPolicy.Governor(); val specs = mutableListOf<NotifPolicy.Spec>()
        var t = 0L
        // 2272 files, one per 5 ms: the text changes every tick, polled every 1 s tick -> all inside 30 s
        for (left in 2272 downTo 1) { g.tick(uploading, AppLifecycle.notificationText(uploading, left, ""), t)?.let { specs += it }; t += 5 }
        g.tick(idle, "", t)?.let { specs += it }                                   // uploading -> idle: the service ends, nothing is posted
        assertTrue("posts=${specs.size}", specs.size <= 2)
        assertEquals(1, g.posts)
        specs.forEach { assertQuiet(it) }
    }
    @Test fun longUpload_textUpdatesAtMostEvery30s_andStayQuiet() {
        val g = NotifPolicy.Governor(); val times = mutableListOf<Long>(); var left = 2000
        var t = 0L
        while (t <= 300_000L) { val s = g.tick(uploading, AppLifecycle.notificationText(uploading, left, ""), t); if (s != null) { times += t; assertQuiet(s) }; left -= 5; t += 1_000 }
        assertEquals(0L, times.first())
        times.zipWithNext().forEach { (a, b) -> assertTrue("gap ${b - a}", b - a >= 30_000L) }
        assertTrue(times.size <= 11)
    }
    @Test fun stateChangePostsImmediately_flightToUploadingAndBack() {
        val g = NotifPolicy.Governor()
        assertNotNull(g.tick(flying, "ROUTE wp 1/3", 0L))
        assertNull(g.tick(flying, "ROUTE wp 2/3", 1_000L))                        // text only: throttled
        assertNotNull(g.tick(uploading, "Uploading 40 files", 2_000L))            // kind change: now
        assertNotNull(g.tick(flying, "HOLD", 3_000L))
        assertEquals(3, g.posts)
    }
    @Test fun idleNeverPosts_andResets() {
        val g = NotifPolicy.Governor(); assertNull(g.tick(idle, "", 0L)); assertEquals(0, g.posts)
        assertNotNull(g.tick(uploading, "Uploading 3 files", 1L)); assertNull(g.tick(idle, "", 2L)); assertNotNull(g.tick(uploading, "Uploading 2 files", 3L))   // a new run posts again
    }
    @Test fun identicalTextNeverReposts() {
        val g = NotifPolicy.Governor(); assertNotNull(g.tick(uploading, "Uploading 5 files", 0L))
        for (k in 1..100) assertNull(g.tick(uploading, "Uploading 5 files", k * 40_000L))
    }
    @Test fun channelsAreFixed_serviceChannelIsNewAndQuiet() {
        assertEquals(4711, NotifPolicy.ID); assertNotEquals(NotifPolicy.OLD_CHANNEL, NotifPolicy.CHANNEL)      // the old HIGH channel can't be lowered
        assertNotEquals(NotifPolicy.CHANNEL, NotifPolicy.ALERT_CHANNEL)
        assertEquals(30_000L, NotifPolicy.MIN_TEXT_INTERVAL_MS)
    }
    private fun assertQuiet(s: NotifPolicy.Spec) {
        assertEquals(NotifPolicy.ID, s.id); assertTrue(s.lowImportance); assertFalse(s.sound); assertFalse(s.vibrate); assertFalse(s.headsUp)
        assertTrue(s.onlyAlertOnce); assertTrue(s.ongoing)
    }

    // ---------------------------------------------------------------- relative obstacle guard
    private val close = ObstacleInfo(front = 1.0f, left = 1.0f, right = 1.0f, tMs = 1_000L)
    private fun filter(layer: SafetyLayer, ob: ObstacleInfo?, fwd: Float = 2.0f): VelCmd {
        var out = VelCmd.ZERO
        repeat(80) { k -> val now = 1_000L + k * 50L; out = layer.filter(VelCmd(fwd, 0f, 0f, 0f), SafetyInput(now, now, now, 5f, 0f, 0f, 0f, 80, ob?.copy(tMs = now), true)).cmd }
        return out
    }
    private val cfg = FlightProfile.NORMAL.safetyConfig(Pilot.NO_FENCE_M)

    @Test fun guardOff_forwardCommandUnchangedEvenWithFront1() {
        val seen = ObstacleGuard.effective(close, realArmed = true, guardOnReal = false)
        assertNull(seen)                                                   // nothing reaches Safety.filter
        val withClose = filter(SafetyLayer(cfg), seen); val noObstacle = filter(SafetyLayer(cfg), null)
        assertEquals(noObstacle.fwd, withClose.fwd, 0f); assertTrue(withClose.fwd > 1.4f)   // slew ramp reached, not zeroed
    }
    @Test fun guardOn_keepsTheOldBehaviour_forwardZeroedAtFront1() {
        val seen = ObstacleGuard.effective(close, realArmed = true, guardOnReal = true)
        assertEquals(close, seen)
        assertEquals(0f, filter(SafetyLayer(cfg), seen).fwd, 0f)           // front >= 0.75 -> forward stopped (unchanged)
        val slow = ObstacleInfo(front = 0.6f, left = 0f, right = 0f, tMs = 1_000L)
        assertTrue(filter(SafetyLayer(cfg), slow).fwd < filter(SafetyLayer(cfg), null).fwd)   // slowing region still slows
    }
    @Test fun simulatorKeepsTheGuard_whenNotArmed() {
        assertEquals(close, ObstacleGuard.effective(close, realArmed = false, guardOnReal = false))   // sim: gate not armed -> unchanged
        assertEquals(0f, filter(SafetyLayer(), ObstacleGuard.effective(close, false, false)).fwd, 0f)
    }
    @Test fun avoidModifierOnlyWhenGuardAllows() {
        assertFalse(ObstacleGuard.avoidActive(avoidToggle = true, realArmed = true, guardOnReal = false))
        assertTrue(ObstacleGuard.avoidActive(true, true, true)); assertTrue(ObstacleGuard.avoidActive(true, false, false))
        assertFalse(ObstacleGuard.avoidActive(false, true, true))
    }
    @Test fun otherSafetyLayersStayWhenGuardOff() {
        val s = SafetyLayer(cfg)
        val low = s.filter(VelCmd(2f, 0f, 0f, 0f), SafetyInput(1_000L, 1_000L, 1_000L, 5f, 0f, 0f, 0f, 20, null, true))     // battery 20% -> RTH/zero
        assertEquals(SafetyAction.RTH, low.action); assertEquals(VelCmd.ZERO, low.cmd)
        val stale = SafetyLayer(cfg).filter(VelCmd(2f, 0f, 0f, 0f), SafetyInput(5_000L, 5_000L, 1_000L, 5f, 0f, 0f, 0f, 80, null, true))   // telemetry lost -> hover
        assertEquals(SafetyAction.HOVER, stale.action)
        assertTrue(filter(SafetyLayer(cfg), null, fwd = 20f).fwd <= FlightProfile.NORMAL.maxH + 1e-3f)                      // speed cap still applies
    }
    @Test fun engageLog_text() {
        assertEquals("obstacle guard: OFF (relative guard disabled in real flight)", ObstacleGuard.engageLog(true, false))
        assertNull(ObstacleGuard.engageLog(false, false)); assertTrue(ObstacleGuard.engageLog(true, true)!!.startsWith("obstacle guard: ON"))
        assertFalse(ObstacleGuard.DEFAULT_REAL); assertEquals("Obstacle slow-down/stop (relative guard)", ObstacleGuard.LABEL)
    }
}
