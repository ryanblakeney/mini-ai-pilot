package com.ryan.dronerelay

import android.content.Context
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Flight recorder: one JSON line per telemetry sample, per command (proposed vs what the safety layer allowed) and per event.
 * On stop the file is sent to the lab server's log sink so the real-aircraft response can be analysed (card S2a).
 * REC-1: camera frames ride along (FrameRecorder) — one k:'f' line per saved frame in the SAME file.
 */
class Recorder(private val ctx: Context, private val onLog: (String) -> Unit,
               private val uploadFile: (File) -> Boolean = { f -> httpUpload(f) }) {
    private var file: File? = null
    private var w: java.io.BufferedWriter? = null
    @Volatile var recording = false; private set
    private var lastTele = 0L
    /** REC-1 pose snapshot for frames: updated on EVERY telemetry call, not just the ~10 Hz logged ones. */
    @Volatile var latestTele: Telemetry? = null; private set
    /** REC-1 frames toggle (prefs "recframes"). The video callback pays exactly one volatile read when off. */
    @Volatile var framesWanted = false
    val frames = FrameRecorder(onLog = onLog, tele = { latestTele }, encoder = Jpeg80Encoder, uploader = { f, base -> httpUploadFrame(f, base) })

    // ---- 0.13.19-field: uploads go through ONE persistent queue owned by [Uploads] (outlives the Activity and this recording).
    /** Test seam: network policy for the synchronous queue run. */
    @Volatile var networkOk: () -> Boolean = { true }
    /** Test seam: run the queue on the calling thread at stop() with THIS recorder's uploaders (Robolectric tests). */
    @Volatile var syncUploads = false
    private val flightsDir get() = File(ctx.getExternalFilesDir(null), "flights")
    /** Queue view with this recorder's (injectable) uploaders: tests only; the app uses [Uploads]. */
    val queue get() = UploadQueue(flightsDir, uploadFile, { f, base -> frames.uploader(f, base) }, { networkOk() }, onLog = onLog, sleep = {})

    @Synchronized fun start() {
        if (recording) return
        val dir = File(ctx.getExternalFilesDir(null), "flights").also { it.mkdirs() }
        val f = File(dir, "flight_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".jsonl")
        file = f; w = f.bufferedWriter(); recording = true
        onLog("recording to ${f.name}")
        var base: String? = null
        if (framesWanted) {
            base = f.nameWithoutExtension
            frames.begin(File(dir, "frames/$base"), base) { s -> line(s); flushLine() }
            event("frames", "on")
        }
        Uploads.active = UploadQueue.Active(f.name, base)    // the queue never touches files that are still being written
    }

    fun stop() {
        // Drain the frame worker FIRST (outside the Recorder lock: its lines come back through line(),
        // which takes this same lock) so its counters are final before the summary line.
        val summary = frames.finish()
        synchronized(this) {
            if (!recording) return
            if (summary != null) event("frames-summary", summary)   // while still recording: line() drops otherwise
            recording = false
            try { w?.flush(); w?.close() } catch (_: Exception) {}
            val f = file ?: return
            onLog("recording saved (${f.length() / 1024} KB), queued for upload")
            Uploads.active = UploadQueue.Active.NONE
            // 0.13.19-field: the log and its frames join the persistent queue; nothing here can cancel an upload in progress.
            if (syncUploads) queue.runOnce() else Uploads.kick(ctx)
        }
    }

    /** test seam: wait for the async upload thread (jsonl first, then frames ascending). */
    fun awaitUploads() = Unit   // uploads run in [Uploads]; tests use [syncUploads]

    private var lastFlush = 0L
    private fun line(s: String) { synchronized(this) { if (recording) try {
        w?.write(s); w?.write("\n")
        val now = System.currentTimeMillis()
        if (now - lastFlush >= 2000) { lastFlush = now; w?.flush() }   // a crash or a pulled battery loses at most 2 s of the flight log
    } catch (_: Exception) {} } }
    /** Frame lines (k:'f') are flushed immediately: their jpgs hit the disk the same moment. */
    private fun flushLine() { synchronized(this) { try { w?.flush() } catch (_: Exception) {} } }

    fun telemetry(t: Telemetry) {
        latestTele = t   // REC-1: frames always sync to the LATEST sample, even sub-90 ms ones
        if (!recording || t.tMs - lastTele < 90) return   // ~10 Hz is plenty
        lastTele = t.tMs
        line("""{"k":"t","t":${t.tMs},"pitch":${t.pitch},"roll":${t.roll},"yaw":${t.yaw},"lat":${t.lat},"lon":${t.lon},"alt":${t.altM},"vn":${t.velN},"ve":${t.velE},"vd":${t.velD},"batt":${t.batteryPct},"gimbal":${t.gimbalPitch},"flying":${t.flying},"sats":${t.sats},"us":${if (t.ultrasonicM.isFinite()) t.ultrasonicM.toString() else "null"},"usu":${t.ultrasonicUsed},"mode":"${t.flightMode}"}""")
    }
    fun command(now: Long, mode: String, proposed: VelCmd, sent: VelCmd, why: List<String>) {
        if (!recording) return
        line("""{"k":"c","t":$now,"mode":"$mode","pf":${proposed.fwd},"pr":${proposed.right},"pd":${proposed.down},"py":${proposed.yawRate},"sf":${sent.fwd},"sr":${sent.right},"sd":${sent.down},"sy":${sent.yawRate},"why":"${why.joinToString(";")}"}""")
    }
    fun sticks(lx: Float, ly: Float, rx: Float, ry: Float) {
        if (!recording) return
        line("""{"k":"s","t":${System.currentTimeMillis()},"lx":$lx,"ly":$ly,"rx":$rx,"ry":$ry}""")
    }
    /** INT-1 live-map lines (k:'g' grid snapshot, 'st' stage ms, 'ps' parallax scale, 'sp' shadow-planner decision): already-built JSON, written only while recording. */
    fun live(jsonLine: String) { if (recording) line(jsonLine) }
    fun event(kind: String, info: String) { line("""{"k":"e","t":${System.currentTimeMillis()},"e":"$kind","i":"${info.replace("\"", "'")}"}""") }
    /** Dev bench FC-simulator lifecycle: start / start-fail / stop with SDK latency, for the plant model. */
    fun simEvent(kind: String, latencyMs: Long, detail: String) { line("""{"k":"sim","t":${System.currentTimeMillis()},"kind":"$kind","latencyMs":$latencyMs,"detail":"${detail.replace("\"", "'")}"}""") }

    internal companion object {
        const val SINK = "http://100.115.127.16:8233/file"
        fun httpUpload(f: File): Boolean = post("$SINK?name=${f.name}", f)
        /** frames land under flights/<flightBase>/ on the sink (see tools/logsink.py). */
        fun httpUploadFrame(f: File, base: String): Boolean = post("$SINK?name=${f.name}&flight=$base", f)
        private fun post(url: String, f: File): Boolean = try {
            val c = URL(url).openConnection() as HttpURLConnection
            c.connectTimeout = 4000; c.readTimeout = 8000; c.requestMethod = "POST"; c.doOutput = true
            c.outputStream.use { it.write(f.readBytes()) }
            val ok = c.responseCode == 200; c.disconnect(); ok
        } catch (e: Exception) { false }
    }
}
