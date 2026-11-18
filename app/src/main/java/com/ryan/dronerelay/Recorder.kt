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
               private val uploadFile: (File) -> Boolean = { f -> httpUpload(f) },
               /** 0.15.0-scale: injected clock for the measured-rate summary (tests make the duration deterministic). */
               private val clock: () -> Long = { System.currentTimeMillis() }) {
    private var file: File? = null
    private var w: java.io.BufferedWriter? = null
    @Volatile var recording = false; private set
    private var lastTele = 0L
    /** REC-1 pose snapshot for frames: updated on EVERY telemetry call, not just the ~10 Hz logged ones. */
    @Volatile var latestTele: Telemetry? = null; private set
    /** REC-1 frames toggle (prefs "recframes"). The video callback pays exactly one volatile read when off. */
    @Volatile var framesWanted = false
    /** 0.15.0-scale SCALE mode (prefs "recscale", only meaningful with framesWanted): 10 Hz gate + JPEG q90 + EVERY telemetry sample logged. */
    @Volatile var scaleMode = false
    /** VID-1a: drone camera sync hooks (MainActivity wires [CameraRecorder]). Both fire while the flight log is STILL OPEN,
     *  so cam-rec-start / cam-rec-stop events land inside this recording's file. Wrapped: a hook can never break recording. */
    @Volatile var onRecordStarted: (() -> Unit)? = null
    @Volatile var onRecordStopped: (() -> Unit)? = null
    /** VID-1b: overlay-checkbox header supplier (MainActivity wires it to prefs via [OverlayChoices.headerLine]).
     *  Called at start(); the returned line is the FIRST line of the log so the lab renderer (VID-2) knows what
     *  overlays this recording asked for. A supplier that throws can never break recording; null = no header line. */
    @Volatile var overlayLine: (() -> String)? = null

    val frames = FrameRecorder(onLog = onLog, tele = { latestTele }, encoder = Jpeg80Encoder, scaleEncoder = Jpeg90Encoder, uploader = { f, base -> httpUploadFrame(f, base) })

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
        teleLines = 0; recStartMs = clock()          // 0.15.0-scale: measured-rate bookkeeping
        onLog("recording to ${f.name}")
        runCatching { overlayLine?.invoke() }.getOrNull()?.let { line(it) }   // VID-1b: overlays header line, BEFORE anything else lands in the file
        var base: String? = null
        if (framesWanted) {
            base = f.nameWithoutExtension
            frames.begin(File(dir, "frames/$base"), base, scale = scaleMode) { s -> line(s); flushLine() }
            event("frames", if (scaleMode) "on scale" else "on")
        }
        Uploads.active = UploadQueue.Active(f.name, base)    // the queue never touches files that are still being written
        runCatching { onRecordStarted?.invoke() }           // VID-1a: camera sync starts HERE (inside the lock: reentrant; the DJI calls are async and non-blocking)
    }

    /** 0.15.6 LIVE upload: the log being written right now, flushed so a snapshot carries everything so far (null when idle). */
    fun currentLogFile(): File? = synchronized(this) { if (!recording) null else { runCatching { w?.flush() }; file } }

    fun stop() {
        // Drain the frame worker FIRST (outside the Recorder lock: its lines come back through line(),
        // which takes this same lock) so its counters are final before the summary line.
        val summary = frames.finish()
        synchronized(this) {
            if (!recording) return
            if (summary != null) {
                // 0.15.0-scale: the MEASURED rates ride the same frames-summary event (never a claimed 10 Hz).
                val rate = RateSummary.summary(frames.savedCount, teleLines, clock() - recStartMs)
                event("frames-summary", "$summary $rate")
                onLog("measured rates: $rate")
            }
            runCatching { onRecordStopped?.invoke() }       // VID-1a: BEFORE the close, so a synchronous camera-stop result still lands in THIS file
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
    /** 0.15.0-scale: k:'t' lines written this recording + the start stamp, for the measured-rate summary at stop. */
    private var teleLines = 0
    private var recStartMs = 0L
    private fun line(s: String) { synchronized(this) { if (recording) try {
        w?.write(s); w?.write("\n")
        val now = System.currentTimeMillis()
        if (now - lastFlush >= 2000) { lastFlush = now; w?.flush() }   // a crash or a pulled battery loses at most 2 s of the flight log
    } catch (_: Exception) {} } }
    /** Frame lines (k:'f') are flushed immediately: their jpgs hit the disk the same moment. */
    private fun flushLine() { synchronized(this) { try { w?.flush() } catch (_: Exception) {} } }

    fun telemetry(t: Telemetry) {
        latestTele = t   // REC-1: frames always sync to the LATEST sample, even sub-90 ms ones
        // 0.15.0-scale: SCALE mode drops the 90 ms gate — EVERY incoming sample is logged (FC state callback is the
        // source rate, ~7.6 Hz observed). The frames target is 10 Hz, but the Fold 7 decode rate caps frames below
        // 10 Hz: the frames-summary at stop carries the REAL measured rate, the app never claims 10.
        if (!recording || (!scaleMode && t.tMs - lastTele < 90)) return
        lastTele = t.tMs; teleLines++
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
    fun event(kind: String, info: String) { line(eventJson(kind, info)) }
    private fun eventJson(kind: String, info: String) = """{"k":"e","t":${System.currentTimeMillis()},"e":"$kind","i":"${info.replace("\"", "'")}"}"""
    /** VID-1a cam-rec-stop / cam-rec-file: sync lines that legitimately arrive seconds AFTER stop() closed the file.
     *  Written into the recording if it is still open, otherwise APPENDED to the last closed flight log (same k:'e' shape,
     *  phone time inside — the lab pairs lines by t, never by file order). */
    fun lateEvent(kind: String, info: String) {
        synchronized(this) {
            if (recording) { line(eventJson(kind, info)); flushLine(); return }
            val f = file ?: return
            if (!f.exists()) return
            runCatching { java.io.FileWriter(f, true).buffered().use { it.write(eventJson(kind, info)); it.write("\n") } }
        }
    }
    /** Dev bench FC-simulator lifecycle: start / start-fail / stop with SDK latency, for the plant model. */
    fun simEvent(kind: String, latencyMs: Long, detail: String) { line("""{"k":"sim","t":${System.currentTimeMillis()},"kind":"$kind","latencyMs":$latencyMs,"detail":"${detail.replace("\"", "'")}"}""") }

    internal companion object {
        const val SINK = "http://100.115.127.16:8233/file"
        fun httpUpload(f: File): Boolean = post("$SINK?name=${f.name}", f)
        /** frames land under flights/<flightBase>/ on the sink (see tools/logsink.py). */
        fun httpUploadFrame(f: File, base: String): Boolean = post("$SINK?name=${f.name}&flight=$base", f)
        /** VID-1c: downloaded drone clips land under flights/<flightBase>/ too — next to the log and frames of their flight. */
        fun httpUploadVideo(f: File, base: String): Boolean = post("$SINK?name=${f.name}&flight=$base", f)
        private fun post(url: String, f: File): Boolean = try {
            val c = URL(url).openConnection() as HttpURLConnection
            c.connectTimeout = 4000; c.readTimeout = 8000; c.requestMethod = "POST"; c.doOutput = true
            c.outputStream.use { it.write(f.readBytes()) }
            val ok = c.responseCode == 200; c.disconnect(); ok
        } catch (e: Exception) { false }
    }
}
