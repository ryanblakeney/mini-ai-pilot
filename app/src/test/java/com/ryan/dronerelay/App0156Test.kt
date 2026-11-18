package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

/** 0.15.6: live upload of the recording in progress + autopilot recordings stop after landing. */
class App0156Test {
    @get:Rule val tmp = TemporaryFolder()

    @Test fun liveQueueSendsSettledFramesOfTheActiveRecordingButNotTheLogOrFreshFrames() {
        val fl = tmp.newFolder("flights"); File(fl, "flight_A.jsonl").writeText("{}\n")
        val d = File(fl, "frames/flight_A").also { it.mkdirs() }
        val old = File(d, "frame_1.jpg").apply { writeBytes(byteArrayOf(1)); setLastModified(10_000L) }
        File(d, "frame_2.jpg").apply { writeBytes(byteArrayOf(1)); setLastModified(19_500L) }   // 0.5 s old: still settling
        val sent = mutableListOf<String>()
        val q = UploadQueue(fl, uploadLog = { f -> sent += "log:${f.name}"; true }, uploadFrame = { f, b -> sent += "$b/${f.name}"; true },
            framesNetworkOk = { true }, sleep = {}, clock = { 20_000L }, liveSettleMs = 1500L)
        q.runOnce { UploadQueue.Active("flight_A.jsonl", "flight_A") }
        assertEquals(listOf("flight_A/frame_1.jpg"), sent)
        assertEquals(setOf(old.name), q.confirmedFrames(d))
    }

    @Test fun withoutLiveTheActiveRecordingWaitsAsBefore() {
        val fl = tmp.newFolder("flights2")
        val d = File(fl, "frames/flight_A").also { it.mkdirs() }
        File(d, "frame_1.jpg").apply { writeBytes(byteArrayOf(1)); setLastModified(1L) }
        val sent = mutableListOf<String>()
        val q = UploadQueue(fl, uploadLog = { true }, uploadFrame = { f, b -> sent += "$b/${f.name}"; true }, framesNetworkOk = { true }, sleep = {}, clock = { 20_000L })
        q.runOnce { UploadQueue.Active("flight_A.jsonl", "flight_A") }
        assertTrue(sent.isEmpty())
    }

    @Test fun autopilotStartedRecordingStopsAfterLanding() {
        var rec = false; val ev = mutableListOf<String>(); var now = 0L
        val s = AutoRecordState(nowMs = { now }, isRecording = { rec }, start = { rec = true; ev += "start" }, stop = { rec = false; ev += "stop" })
        fun t(ms: Long, fly: Boolean) = Telemetry(ms, "t", 0.0, 0.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 80, 0.0, fly, 12)
        rec = true; s.autopilotStarted()                 // the autopilot started the recorder mid-flight
        s.autoRecord(t(1000, true)); s.autoRecord(t(2000, false)); s.autoRecord(t(7000, false))
        assertEquals(listOf("stop"), ev); assertFalse(rec)
    }
}
