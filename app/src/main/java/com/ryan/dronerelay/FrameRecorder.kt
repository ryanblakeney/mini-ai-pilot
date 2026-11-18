package com.ryan.dronerelay

import java.io.ByteArrayOutputStream
import java.io.File
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.atomic.AtomicInteger

/** Injected-clock rate gate: at most one pass per intervalMs (200 ms = 5 Hz; SCALE re-arms it at 100 ms = 10 Hz). Pure JVM, unit-testable. */
class FrameGate(private var intervalMs: Long = 200, private val now: () -> Long = { System.currentTimeMillis() }) {
    private var armed = false
    private var last = 0L
    fun reset() { armed = false; last = 0L }
    /** 0.15.0-scale: the interval is chosen at begin() (SCALE mode = 100 ms), reset on every new recording. */
    fun setInterval(ms: Long) { intervalMs = ms }
    fun take(): Boolean {
        val t = now()
        if (armed && t - last < intervalMs) return false
        armed = true; last = t
        return true
    }
}

/** Bitmap/RgbFrame -> JPEG bytes, behind an interface so JVM tests inject fake bytes without Bitmaps. */
fun interface FrameEncoder { fun encode(payload: Any): ByteArray? }

private class Shot(val payload: Any, val frameMs: Long)

/**
 * REC-1: camera frames synced with pose. Each SAVED frame = frame_<frameMs>.jpg under
 * <flights>/frames/<flightBase>/ plus one k:'f' line in the flight jsonl carrying the latest pose
 * (age = frameMs - tele.tMs). Owned by Recorder; Recorder wires begin/finish/upload into start/stop.
 * The video callback only pays the gate + a bounded queue offer (drop with a count, never block);
 * encoding and disk live on the worker thread. Median convention everywhere here: sorted, lower-middle.
 */
class FrameRecorder(
    private val onLog: (String) -> Unit = {},
    private val tele: () -> Telemetry? = { null },
    /** Android glue (Jpeg80Encoder) is installed by Recorder; tests inject fake bytes here. */
    var encoder: FrameEncoder = FrameEncoder { null },
    /** 0.15.0-scale: SCALE mode encodes with this instead (Jpeg90Encoder); REC-1 never touches it. Tests inject fake bytes too. */
    var scaleEncoder: FrameEncoder = FrameEncoder { null },
    /** (file, flightBase) -> ok. Recorder installs the sink POST; tests swap this (test seam, like encoder). */
    var uploader: (File, String) -> Boolean = { _, _ -> false },
    private val clock: () -> Long = { System.currentTimeMillis() },
    private val gateMs: Long = 200,
    /** 0.15.0-scale: SCALE mode targets 10 Hz. NOTE: the Fold 7 decode rate caps frames below 10 Hz — the app LOGS the real rate, never claims 10. */
    private val scaleGateMs: Long = 100,
    private val cap: Int = 3600,                       // max frames per flight; after that, counted drops
    private val queueCap: Int = 8,
    @Volatile var sync: Boolean = false,               // tests run the pipeline inline (deterministic, no threads)
) {
    private val gate = FrameGate(gateMs, clock)
    @Volatile private var active = false
    private var framesDir: File? = null
    private var flightBase = ""
    private var emit: (String) -> Unit = {}
    private var activeEncoder: FrameEncoder = encoder   // begin(scale) picks encoder vs scaleEncoder
    private val queue = LinkedBlockingQueue<Any>(queueCap)
    private val poison = Any()
    private var worker: Thread? = null

    private val saved = AtomicInteger()
    private val dropped = AtomicInteger()
    private val ages = ArrayList<Long>()               // written by the worker only (finish joins it before reading)
    private val jpgMs = ArrayList<Long>()
    private val savedFiles = ArrayList<File>()         // write order = frameMs ascending (single worker, FIFO)

    /** Recorder.start() calls this: dir = <flights>/frames/<base>, lineOut appends to the SAME flight jsonl.
     *  scale = true (0.15.0-scale SCALE mode): 10 Hz gate + scaleEncoder; REC-1 (scale=false) stays byte-identical. */
    fun begin(dir: File, base: String, scale: Boolean = false, lineOut: (String) -> Unit) {
        synchronized(this) {
            framesDir = dir.also { it.mkdirs() }; flightBase = base; emit = lineOut
            saved.set(0); dropped.set(0); ages.clear(); jpgMs.clear(); savedFiles.clear()
            queue.clear(); gate.reset()
            activeEncoder = if (scale) scaleEncoder else encoder
            gate.setInterval(if (scale) scaleGateMs else gateMs)
            active = true
            if (!sync) worker = Thread {
                while (true) { val it = queue.take(); if (it === poison) break; process(it as Shot) }
            }.also { it.isDaemon = true; it.start() }
        }
    }

    /** The capture callback asks this BEFORE doing the (expensive) conversion; one clock read when denied. */
    fun gate(): Boolean = active && gate.take()

    /** Enqueue one captured frame. Returns false if dropped (cap or full queue — always counted, never silent). */
    fun offer(payload: Any, frameMs: Long): Boolean {
        if (!active) return false
        if (saved.get() >= cap) { dropped.incrementAndGet(); return false }
        return if (sync) { process(Shot(payload, frameMs)); true }
        else queue.offer(Shot(payload, frameMs)).also { if (!it) dropped.incrementAndGet() }
    }

    /** Recorder.stop() calls this OUTSIDE the Recorder lock (the frame lines go through Recorder.line()).
     *  Returns the frames-summary info string, or null if frames were never active. */
    fun finish(): String? {
        val w: Thread?
        synchronized(this) {
            if (!active) return null
            active = false
            w = worker; worker = null
            w?.let { queue.put(poison) }
        }
        w?.join(5000)   // drain: every queued frame lands in the jsonl before the writer closes
        val n = saved.get(); val m = dropped.get()
        val valid = ages.filter { it >= 0 }   // -1 = no telemetry yet: counted, excluded from median/max
        val med = if (valid.isEmpty()) "age med none" else "age med ${sortedSetMedian(valid)}"
        val max = if (valid.isEmpty()) "age max none" else "age max ${valid.max()}"
        val avg = if (jpgMs.isEmpty()) 0L else jpgMs.sum() / jpgMs.size
        // cap hit: 'saved 3600 dropped M (cap 3600)' per spec; otherwise the plain 'cap C'.
        return "saved $n dropped $m " + (if (n >= cap) "(cap $cap)" else "cap $cap") + " $med $max jpg ms avg $avg"
    }

    /** jsonl already uploaded, then frames ascending by time on the same thread; stop after 3 consecutive failures. */
    fun uploadAll(up: (File, String) -> Boolean = uploader): Pair<Int, Int> {
        var ok = 0; var fails = 0
        for (f in savedFiles.toList()) {
            if (fails >= 3) break
            if (up(f, flightBase)) { ok++; fails = 0 } else fails++
        }
        return ok to savedFiles.size
    }

    /** median: sort, lower-middle index ((n-1)/2) — documented convention. */
    private fun sortedSetMedian(values: List<Long>): Long = values.sorted()[(values.size - 1) / 2]

    private fun process(shot: Shot) {
        val dir = framesDir ?: return
        if (!active && !sync) { dropped.incrementAndGet(); return }   // queued but stop was pressed: counted, never silent
        val t0 = System.currentTimeMillis()
        val bytes = try { activeEncoder.encode(shot.payload) } catch (e: Exception) { null }
        if (bytes == null) { dropped.incrementAndGet(); return }
        val elapsed = System.currentTimeMillis() - t0
        val t = tele()
        try { File(dir, "frame_${shot.frameMs}.jpg").writeBytes(bytes) } catch (e: Exception) { dropped.incrementAndGet(); return }
        synchronized(this) {
            saved.incrementAndGet()
            ages.add(if (t == null) -1L else shot.frameMs - t.tMs)
            jpgMs.add(elapsed)
            savedFiles.add(File(dir, "frame_${shot.frameMs}.jpg"))
        }
        emit(frameLine(shot.frameMs, t, "frames/$flightBase/frame_${shot.frameMs}.jpg"))
    }

    /** The k:'f' contract v2 (docs/REC1_FORMAT.md). Doubles print as JSON numbers; null pose fields stay null.
     *  v2 is ADDITIVE (0.15.0-scale): us = ultrasonic m or null, usok = ultrasonic in use, vp = vision-positioning,
     *  vts = decoder frame timestamp if MSDK exposed one — it does NOT (VideoDataListener.onReceive(byte[], int) and
     *  DJICodecManager.YuvDataCallback carry no timestamp), so vts is always null and the decode wall-clock in t is the honest stamp. */
    private fun frameLine(frameMs: Long, t: Telemetry?, img: String): String {
        fun d(v: Double?) = v?.toString() ?: "null"
        val age = if (t == null) -1L else frameMs - t.tMs
        val us = if (t != null && t.ultrasonicM.isFinite()) t.ultrasonicM.toString() else "null"
        return """{"k":"f","t":$frameMs,"img":"$img","age":$age,"lat":${d(t?.lat)},"lon":${d(t?.lon)},"alt":${d(t?.altM)},"vn":${d(t?.velN)},"ve":${d(t?.velE)},"vd":${d(t?.velD)},"pitch":${d(t?.pitch)},"roll":${d(t?.roll)},"yaw":${d(t?.yaw)},"gimbal":${d(t?.gimbalPitch)},"us":$us,"usok":${t?.ultrasonicUsed ?: false},"vp":${t?.visionPos ?: false},"vts":null}"""
    }

    val savedCount: Int get() = saved.get()
}

/** Shared Bitmap/RgbFrame -> JPEG glue (quality parameterised). Same lifecycle rules as Jpeg80Encoder. */
private object JpegGlue {
    fun encode(payload: Any, quality: Int): ByteArray? {
        return try {
            val bmp = when (payload) {
                is android.graphics.Bitmap -> payload
                is RgbFrame -> android.graphics.Bitmap.createBitmap(payload.argb, payload.w, payload.h, android.graphics.Bitmap.Config.ARGB_8888)
                else -> return null
            }
            try {
                val bo = ByteArrayOutputStream()
                if (!bmp.compress(android.graphics.Bitmap.CompressFormat.JPEG, quality, bo)) null else bo.toByteArray()
            } finally { if (payload is RgbFrame) bmp.recycle() }
        } catch (e: Exception) { null }
    }
}

/**
 * Android glue: 960x540 JPEG at quality 80. An RgbFrame (DJI path) is copied into a Bitmap here and the
 * copy is recycled after compress; a Bitmap payload (Sim path) belongs to the link — never recycled here.
 */
object Jpeg80Encoder : FrameEncoder {
    override fun encode(payload: Any): ByteArray? = JpegGlue.encode(payload, 80)
}

/** 0.15.0-scale: SCALE-mode encoder — the same 960x540 frame at JPEG quality 90 (depth-label work wants fewer artefacts). */
object Jpeg90Encoder : FrameEncoder {
    override fun encode(payload: Any): ByteArray? = JpegGlue.encode(payload, 90)
}
