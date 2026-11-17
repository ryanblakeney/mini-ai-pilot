package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** 0.13.19-field: app switching never stops anything; only STOP / stick / safety / swipe-away do. */
class AppLifecycleTest {
    private val idle = AppLifecycle.State(linked = false, engaged = false, recording = false)
    private val linked = idle.copy(linked = true)
    private val flying = linked.copy(engaged = true, recording = true)

    @Test fun serviceRunsWhenLinkedOrAnythingInProgress() {
        assertFalse(AppLifecycle.serviceNeeded(idle))
        assertTrue(AppLifecycle.serviceNeeded(linked))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(recording = true)))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(uploading = true)))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(engaged = true)))
    }
    @Test fun serviceNeeded_anyOfQueueRecordingLinkedArmed_offWhenAllIdle() {
        assertFalse(AppLifecycle.serviceNeeded(idle))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(uploading = true)))     // phone not linked, just uploading (today's Samsung freeze)
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(recording = true)))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(linked = true)))
        assertTrue(AppLifecycle.serviceNeeded(idle.copy(armed = true)))
        for (l in listOf(false, true)) for (e in listOf(false, true)) for (r in listOf(false, true)) for (u in listOf(false, true)) for (a in listOf(false, true))
            assertEquals(l || e || r || u || a, AppLifecycle.serviceNeeded(AppLifecycle.State(l, e, r, u, a)))
    }
    @Test fun serviceTypes_dataSyncForUploads_connectedDeviceForFlight() {
        assertEquals(setOf(AppLifecycle.FgType.DATA_SYNC), AppLifecycle.serviceTypes(idle.copy(uploading = true)))
        assertEquals(setOf(AppLifecycle.FgType.CONNECTED_DEVICE), AppLifecycle.serviceTypes(linked))
        assertEquals(setOf(AppLifecycle.FgType.CONNECTED_DEVICE, AppLifecycle.FgType.DATA_SYNC), AppLifecycle.serviceTypes(linked.copy(uploading = true)))
        assertEquals(setOf(AppLifecycle.FgType.CONNECTED_DEVICE), AppLifecycle.serviceTypes(idle.copy(armed = true)))
    }
    @Test fun notificationText_uploadingOnly_saysUploadingNFiles() {
        assertEquals("Uploading 2272 files", AppLifecycle.notificationText(idle.copy(uploading = true), 2272, ""))
        assertEquals("ROUTE wp 2/3 - uploading 40 files", AppLifecycle.notificationText(flying.copy(uploading = true), 40, "ROUTE wp 2/3"))
        assertEquals("HOLD", AppLifecycle.notificationText(flying, 0, "HOLD"))
    }
    @Test fun wakeLockOnlyWhenSomethingRuns_lightWhenJustLinked() {
        assertFalse(AppLifecycle.wakeLockNeeded(linked))
        assertTrue(AppLifecycle.wakeLockNeeded(linked.copy(engaged = true)))
        assertTrue(AppLifecycle.wakeLockNeeded(linked.copy(recording = true)))
        assertTrue(AppLifecycle.wakeLockNeeded(linked.copy(uploading = true)))
        assertTrue(AppLifecycle.wakeLockNeeded(linked.copy(armed = true)))
    }
    @Test fun leavingTheScreenStopsNothing() {
        val a = AppLifecycle.onLeaveScreen(flying)
        assertTrue(a.contains("keep flying current mode")); assertTrue(a.contains("keep recording same file"))
        assertTrue(a.contains("keep pc link (own watchdog)")); assertTrue(a.contains("keep uploads")); assertTrue(a.contains("start service"))
        assertTrue(a.none { it.contains("stop", ignoreCase = true) && !it.contains("keep") })
    }
    @Test fun returningReattachesWithoutReArmOrRestart() {
        val a = AppLifecycle.onReturn(flying)
        assertTrue(a.contains("reattach ui")); assertTrue(a.none { it.contains("arm") || it.contains("restart") || it.contains("engage") })
    }
    @Test fun swipeAway_leavesAircraftSafe_thenClosesRecording_queueKept() {
        assertEquals(listOf(AppLifecycle.Step.SEND_ZERO_AND_RELEASE, AppLifecycle.Step.STOP_RECORDING, AppLifecycle.Step.KICK_UPLOADS), AppLifecycle.onTaskRemoved(flying))
        assertEquals(listOf(AppLifecycle.Step.KICK_UPLOADS), AppLifecycle.onTaskRemoved(linked))
    }
    @Test fun screenOffOnSequence_armStateUntouched() {
        val g = RealFlightGate()
        val i = RealInputs(1_000L, 900L, true, 12, true, 80, 3.0, 33.0, -97.0, true, false, true, 33.0, -97.0)
        assertTrue(g.arm(i).ok)
        AppLifecycle.onLeaveScreen(flying); AppLifecycle.onReturn(flying)       // nothing in the lifecycle touches the gate
        assertTrue(g.armed); assertNull(g.check(i))
    }
    @Test fun recordingContinuesAcrossAppSwitch_sameFile() {
        var recording = false; var starts = 0; var stops = 0
        val a = AutoRecordState(nowMs = { 0L }, isRecording = { recording }, start = { recording = true; starts++ }, stop = { recording = false; stops++ })
        val t = Telemetry(1L, "t", 0.0, 0.0, 0.0, 33.0, -97.0, 3.0, 0.0, 0.0, 0.0, 80, 0.0, true, 12)
        a.autoRecord(t); assertTrue(recording)
        a.pause()                                                              // app switch
        a.autoRecord(t.copy(tMs = 2L)); a.pause(); a.autoRecord(t.copy(tMs = 3L))
        assertTrue(recording); assertEquals(1, starts); assertEquals(0, stops)   // one file, never split
    }
}
