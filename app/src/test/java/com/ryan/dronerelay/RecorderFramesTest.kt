package com.ryan.dronerelay

import android.app.Application
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import java.io.File

/**
 * Recorder <-> FrameRecorder wiring (REC-1): the k:'f' line always syncs to the LATEST telemetry sample
 * (even sub-90 ms ones the ~10 Hz writer skips), and on stop the jsonl uploads first, then frames ascending.
 * Robolectric for Context (external files dir); pipeline forced synchronous; fake encoder/uploader (no network, no real JPEGs).
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34], application = Application::class)
class RecorderFramesTest {
    /** 0.13.19-field: the post-flight upload also scans the whole frames backlog, so each test starts from an empty sandbox flights dir. */
    @org.junit.Before fun cleanSandbox() { File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights").deleteRecursively() }
    private fun tele(tMs: Long, lat: Double) = Telemetry(
        tMs, "test", 1.0, 2.0, 3.0, lat, 9.0, 10.0, 0.0, 0.0, 0.0, 90, -4.0, true, 10)

    private class Rig(val uploads: MutableList<String>) {
        val logs = mutableListOf<String>()
        val recorder: Recorder
        init {
            val ctx = RuntimeEnvironment.getApplication()
            recorder = Recorder(ctx, { logs += it }, uploadFile = { f -> uploads += "jsonl:" + f.name; true })
            recorder.framesWanted = true
            recorder.frames.encoder = FrameEncoder { byteArrayOf(0xff.toByte(), 0xd8.toByte()) }
            recorder.frames.uploader = { f, _ -> uploads += f.name; true }
            recorder.frames.sync = true
            recorder.networkOk = { true }          // network present in this rig
            recorder.syncUploads = true            // run the persistent queue on this thread with this rig's fake uploaders
        }
        fun jsonl(): File = File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights")
            .listFiles { _, n -> n.endsWith(".jsonl") }!!.single()
        fun flightLines(): List<String> = jsonl().readLines().filter { it.isNotBlank() }
    }

    // (g) the snapshot used is the LATEST received telemetry — including samples the 10 Hz gate skips
    @Test fun frameUsesLatestTelemetryEvenSub90ms() {
        val rig = Rig(mutableListOf())
        rig.recorder.start()
        rig.recorder.telemetry(tele(1000, 1.0))     // logged (t line)
        rig.recorder.telemetry(tele(1050, 2.0))     // 50 ms later: too fast to log, but must update the snapshot
        assertTrue(rig.recorder.frames.offer("p", 1060))
        val fl = JSONObject(rig.flightLines().first { JSONObject(it).optString("k") == "f" })
        assertEquals(10L, fl.getLong("age"))                        // 1060 - 1050 (latest), not 1060 - 1000
        assertEquals(2.0, fl.getDouble("lat"), 1e-9)                // from the sub-90 ms sample
        assertEquals("frames/${rig.jsonl().nameWithoutExtension}/frame_1060.jpg", fl.getString("img"))
    }

    // (f) upload order: jsonl first, then frames ascending through the persistent upload queue (manifests written)
    @Test fun stopUploadsJsonlFirstThenFramesAscending() {
        val rig = Rig(mutableListOf())
        rig.recorder.start()
        rig.recorder.telemetry(tele(1000, 1.0))
        for (ms in listOf(1000L, 1200L, 1400L)) assertTrue(rig.recorder.frames.offer("p", ms))
        rig.recorder.stop()
        rig.recorder.awaitUploads()
        assertEquals(4, rig.uploads.size)
        assertTrue(rig.uploads.first(), rig.uploads[0].startsWith("jsonl:flight_"))
        assertEquals(listOf("frame_1000.jpg", "frame_1200.jpg", "frame_1400.jpg"), rig.uploads.drop(1))
        assertTrue(rig.logs.toString(), rig.logs.any { it == "upload queue: 0 files left (4 uploaded)" })
        val dir = File(rig.jsonl().parentFile, "frames/" + rig.jsonl().nameWithoutExtension)
        assertEquals(setOf("frame_1000.jpg", "frame_1200.jpg", "frame_1400.jpg"), rig.recorder.queue.confirmedFrames(dir))   // manifest written
        assertEquals(setOf(rig.jsonl().name), rig.recorder.queue.confirmedLogs())
        assertTrue(dir.listFiles()!!.count { it.name.endsWith(".jpg") } == 3)                                           // nothing deleted
        val ev = JSONObject(rig.flightLines().first { JSONObject(it).optString("e") == "frames" })
        assertEquals("on", ev.getString("i"))
        val sum = JSONObject(rig.flightLines().first { JSONObject(it).optString("e") == "frames-summary" })
        assertTrue(sum.getString("i"), sum.getString("i").startsWith("saved 3 dropped 0 cap 3600"))
    }

    // frames off (default): start/stop must not touch the frames machinery or emit frames events
    @Test fun framesOffLeavesJsonlClean() {
        val uploads = mutableListOf<String>()
        val logs = mutableListOf<String>()
        val r = Recorder(RuntimeEnvironment.getApplication(), { logs += it }, uploadFile = { uploads += it.name; true })
        r.networkOk = { false }; r.syncUploads = true
        r.telemetry(tele(1000, 1.0))
        assertFalse(r.frames.gate())                                // inactive: never passes
        assertFalse(r.frames.offer("p", 1000))                      // and never accepts
        r.start(); r.stop(); r.awaitUploads()
        assertTrue(logs.none { it.startsWith("frames") })
        assertEquals(1, uploads.size)                               // just the jsonl
    }

    // 0.15.0-scale SCALE mode: the 90 ms gate is dropped (EVERY incoming sample is logged) and the measured
    // rates ride the frames-summary event + one onLog line. Injected clock -> deterministic duration.
    @Test fun scaleModeLogsEverySampleAndMeasuresRates() {
        val uploads = mutableListOf<String>()
        val logs = mutableListOf<String>()
        var fake = 1000L
        val ctx = RuntimeEnvironment.getApplication()
        val r = Recorder(ctx, { logs += it }, uploadFile = { uploads += it.name; true }, clock = { fake })
        r.framesWanted = true; r.scaleMode = true
        r.frames.encoder = FrameEncoder { byteArrayOf(0xff.toByte(), 0xd8.toByte()) }
        r.frames.scaleEncoder = FrameEncoder { byteArrayOf(0xff.toByte(), 0xd8.toByte()) }   // SCALE mode encodes with scaleEncoder
        r.frames.uploader = { _, _ -> true }
        r.frames.sync = true
        r.networkOk = { true }; r.syncUploads = true
        r.start()
        // 50 ms apart: REC-1 would write 1 of these 4; SCALE must write ALL FOUR.
        for (ms in listOf(1000L, 1050L, 1100L, 1150L)) r.telemetry(tele(ms, 1.0))
        r.frames.offer("p", 1150)
        fake = 2000L                                                 // 1000 ms recording
        r.stop()
        val lines = File(ctx.getExternalFilesDir(null), "flights").listFiles { _, n -> n.endsWith(".jsonl") }!!
            .single().readLines().filter { it.isNotBlank() }.map { JSONObject(it) }
        assertEquals(4, lines.count { it.optString("k") == "t" })   // every sample, no 90 ms gate
        val ev = lines.first { it.optString("e") == "frames" }
        assertEquals("on scale", ev.getString("i"))                  // SCALE mode announces itself in the log
        val sum = lines.first { it.optString("e") == "frames-summary" }.getString("i")
        assertTrue(sum, sum.startsWith("saved 1 dropped 0 cap 3600"))
        assertTrue(sum, sum.contains("frames 1.0 Hz tele 4.0 Hz"))  // measured, not claimed
        assertTrue(logs.toString(), logs.any { it == "measured rates: frames 1.0 Hz tele 4.0 Hz" })
        // REC-1 (scaleMode = false) keeps the ~10 Hz gate: from 50 ms-apart samples it writes ~every 100 ms -> 2 of 4
        val logs2 = mutableListOf<String>()
        val r2 = Recorder(ctx, { logs2 += it }, uploadFile = { true }, clock = { fake })
        r2.networkOk = { false }; r2.syncUploads = true
        r2.start(); for (ms in listOf(1000L, 1050L, 1100L, 1150L)) r2.telemetry(tele(ms, 1.0)); r2.stop()
        val tLines = File(ctx.getExternalFilesDir(null), "flights").listFiles { _, n -> n.endsWith(".jsonl") }!!
            .sortedBy { it.name }.last().readLines().filter { it.isNotBlank() }.count { it.contains("\"k\":\"t\"") }
        assertEquals(2, tLines)
    }
}
