package com.ryan.dronerelay

import android.app.Application
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import java.io.File

/**
 * VID-1a Recorder-side seams (Robolectric for the file, like RecorderFramesTest):
 *  - the camera hooks fire from start()/stop() while the flight log is OPEN, so cam-rec-start/stop events land in it,
 *  - lateEvent appends k:'e' lines to the last closed flight log (cam-rec-stop result / cam-rec-file can lag seconds),
 *  - a hook that throws can never break the app's own recording (frames unaffected).
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34], application = Application::class)
class RecorderCameraHooksTest {
    @org.junit.Before fun cleanSandbox() { File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights").deleteRecursively() }

    private class Rig {
        val logs = mutableListOf<String>()
        val recorder: Recorder
        init {
            recorder = Recorder(RuntimeEnvironment.getApplication(), { logs += it }, uploadFile = { true })
            recorder.networkOk = { true }          // like RecorderFramesTest: queue runs synchronously with the stubbed uploader (no network)
            recorder.syncUploads = true
        }
        fun jsonl(): File = File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights")
            .listFiles { _, n -> n.endsWith(".jsonl") }!!.single()
        fun flightLines(): List<String> = jsonl().readLines().filter { it.isNotBlank() }
    }

    @Test fun hooksFireWhileTheLogFileIsOpenAndEventsLandInIt() {
        val r = Rig()
        val order = mutableListOf<String>()
        r.recorder.onRecordStarted = { r.recorder.event("cam-rec-start", "RECORD_VIDEO + VIDEO_NORMAL ok, startRecordVideo ok"); order += "started" }
        r.recorder.onRecordStopped = { r.recorder.event("cam-rec-stop", "stopRecordVideo ok"); order += "stopped" }
        r.recorder.start()
        r.recorder.telemetry(Telemetry(1000L, "test", 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 90, 0.0, true, 10))
        r.recorder.stop()
        assertEquals(listOf("started", "stopped"), order)
        val lines = r.flightLines()
        assertTrue(lines.any { it.contains("\"e\":\"cam-rec-start\"") })
        assertTrue(lines.any { it.contains("\"e\":\"cam-rec-stop\"") })
        assertTrue(lines.any { it.contains("\"k\":\"t\"") })
        // the stop event comes after the last telemetry line (same file, same recording)
        assertTrue(lines.indexOfFirst { it.contains("cam-rec-stop") } > lines.indexOfFirst { it.contains("\"k\":\"t\"") })
    }

    @Test fun lateEventAppendsToTheClosedFlightLog() {
        val r = Rig()
        r.recorder.start(); r.recorder.stop()
        r.recorder.lateEvent("cam-rec-file", "DJI_0007.MOV (3 file(s) on SD, index 7)")
        val lines = r.flightLines()
        val last = lines.last()
        assertTrue(last.contains("\"k\":\"e\"") && last.contains("\"e\":\"cam-rec-file\"") && last.contains("DJI_0007.MOV"))
        // and while a recording is OPEN, lateEvent is just a normal in-file event
        r.recorder.start()
        r.recorder.lateEvent("cam-rec-stop", "stopRecordVideo ok")
        assertTrue(r.recorder.currentLogFile()!!.readText().contains("\"e\":\"cam-rec-stop\""))
        r.recorder.stop()
    }

    @Test fun lateEventWithoutAnyRecordingIsHarmless() {
        val r = Rig()
        r.recorder.lateEvent("cam-rec-file", "ghost")   // no recording ever: no file, no throw, nothing created
        val dir = File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights")
        assertTrue(dir.listFiles { _, n -> n.endsWith(".jsonl") }.isNullOrEmpty())
    }

    @Test fun aThrowingHookNeverBreaksRecording() {
        val r = Rig()
        r.recorder.onRecordStarted = { throw IllegalStateException("camera glue exploded") }
        r.recorder.onRecordStopped = { throw IllegalStateException("camera glue exploded again") }
        r.recorder.start()
        assertTrue(r.recorder.recording)
        r.recorder.telemetry(Telemetry(1000L, "test", 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 90, 0.0, true, 10))
        r.recorder.stop()
        assertFalse(r.recorder.recording)
        assertTrue(r.flightLines().any { it.contains("\"k\":\"t\"") })   // the app's own recording unaffected
    }

    @Test fun doubleStartAndDoubleStopStaySafe() {
        val r = Rig()
        var n = 0
        r.recorder.onRecordStarted = { n++ }
        r.recorder.start(); r.recorder.start()
        r.recorder.stop(); r.recorder.stop()
        assertEquals(1, n)          // started exactly once per recording; hooks follow the recorder, not the call count
    }
}
