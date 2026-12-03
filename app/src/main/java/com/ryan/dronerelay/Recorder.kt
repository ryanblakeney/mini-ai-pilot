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
 */
class Recorder(private val ctx: Context, private val onLog: (String) -> Unit) {
    private var file: File? = null
    private var w: java.io.BufferedWriter? = null
    @Volatile var recording = false; private set
    private var lastTele = 0L

    @Synchronized fun start() {
        if (recording) return
        val dir = File(ctx.getExternalFilesDir(null), "flights").also { it.mkdirs() }
        val f = File(dir, "flight_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".jsonl")
        file = f; w = f.bufferedWriter(); recording = true
        onLog("recording to ${f.name}")
    }

    @Synchronized fun stop() {
        if (!recording) return
        // clean-close marker first, written straight to the writer (line() would drop it: recording flips below)
        try { w?.write("""{"k":"e","t":${System.currentTimeMillis()},"e":"rec_stop","i":"closed"}"""); w?.write("\n") } catch (_: Exception) {}
        recording = false
        try { w?.flush(); w?.close() } catch (_: Exception) {}
        val f = file ?: return
        onLog("recording saved (${f.length() / 1024} KB), uploading")
        Thread { onLog(if (upload(f)) "flight file uploaded to the lab server" else "upload failed (file kept on the phone: ${f.absolutePath})") }.start()
    }

    private var lastFlush = 0L
    private fun line(s: String) { synchronized(this) { if (recording) try {
        w?.write(s); w?.write("\n")
        val now = System.currentTimeMillis()
        if (now - lastFlush >= 2000) { lastFlush = now; w?.flush() }   // a crash or a pulled battery loses at most 2 s of the flight log
    } catch (_: Exception) {} } }

    /** JSON sanitizer: a raw NaN/Infinity interpolated into a line makes the whole line invalid strict JSON
     *  (proven by the flight corpus). Any non-finite number is written as null instead. */
    private fun num(v: Any): String = if (v is Number && !v.toDouble().isFinite()) "null" else v.toString()

    fun telemetry(t: Telemetry) {
        if (!recording || t.tMs - lastTele < 90) return   // ~10 Hz is plenty
        lastTele = t.tMs
        line("""{"k":"t","t":${num(t.tMs)},"pitch":${num(t.pitch)},"roll":${num(t.roll)},"yaw":${num(t.yaw)},"lat":${num(t.lat)},"lon":${num(t.lon)},"alt":${num(t.altM)},"vn":${num(t.velN)},"ve":${num(t.velE)},"vd":${num(t.velD)},"batt":${num(t.batteryPct)},"gimbal":${num(t.gimbalPitch)},"flying":${num(t.flying)},"sats":${num(t.sats)},"mode":"${t.flightMode}"}""")
    }
    fun command(now: Long, mode: String, proposed: VelCmd, sent: VelCmd, why: List<String>) {
        if (!recording) return
        line("""{"k":"c","t":${num(now)},"mode":"$mode","pf":${num(proposed.fwd)},"pr":${num(proposed.right)},"pd":${num(proposed.down)},"py":${num(proposed.yawRate)},"sf":${num(sent.fwd)},"sr":${num(sent.right)},"sd":${num(sent.down)},"sy":${num(sent.yawRate)},"why":"${why.joinToString(";")}"}""")
    }
    fun sticks(lx: Float, ly: Float, rx: Float, ry: Float) {
        if (!recording) return
        line("""{"k":"s","t":${num(System.currentTimeMillis())},"lx":${num(lx)},"ly":${num(ly)},"rx":${num(rx)},"ry":${num(ry)}}""")
    }
    fun event(kind: String, info: String) { line("""{"k":"e","t":${System.currentTimeMillis()},"e":"$kind","i":"${info.replace("\"", "'")}"}""") }
    @Volatile private var lastVoxelMs = 0L
    /** 1 Hz 3D voxel-world snapshot (confirmed occupied voxel centres [n,e,u]) for study & 3D social video renders. */
    fun voxelMap(now: Long, posN: Float, posE: Float, zAgl: Float, yawDeg: Float, flatNeu: FloatArray) {
        if (!recording || flatNeu.isEmpty() || now - lastVoxelMs < 950L) return
        lastVoxelMs = now
        val sb = StringBuilder(flatNeu.size * 7 + 80)
        sb.append("""{"k":"v3d","t":${num(now)},"pos":[""").append(fmt2(posN)).append(',').append(fmt2(posE)).append(',').append(fmt2(zAgl))
            .append("""],"yaw":""").append(fmt2(yawDeg)).append(""","pts":[""")
        var i = 0
        while (i + 2 < flatNeu.size) {
            if (i > 0) sb.append(',')
            sb.append('[').append(fmt2(flatNeu[i])).append(',').append(fmt2(flatNeu[i + 1])).append(',').append(fmt2(flatNeu[i + 2])).append(']')
            i += 3
        }
        sb.append("]}")
        line(sb.toString())
    }
    private fun fmt2(v: Float): String = if (!v.isFinite()) "null" else String.format(java.util.Locale.US, "%.2f", v)

    /** Dev bench FC-simulator lifecycle: start / start-fail / stop with SDK latency, for the plant model. */
    fun simEvent(kind: String, latencyMs: Long, detail: String) { line("""{"k":"sim","t":${System.currentTimeMillis()},"kind":"$kind","latencyMs":$latencyMs,"detail":"${detail.replace("\"", "'")}"}""") }

    private fun upload(f: File): Boolean = try {
        val c = URL("http://100.115.127.16:8233/file?name=${f.name}").openConnection() as HttpURLConnection
        c.connectTimeout = 4000; c.readTimeout = 8000; c.requestMethod = "POST"; c.doOutput = true
        c.outputStream.use { it.write(f.readBytes()) }
        val ok = c.responseCode == 200; c.disconnect(); ok
    } catch (e: Exception) { false }

    /** Boot/resume sweep: upload flight_*.jsonl that a crash or battery pull left behind (never the
     *  file being recorded right now). Uploads run on a worker thread; onDone gets the count. */
    fun recoverUnuploaded(onDone: (Int) -> Unit) {
        val dir = File(ctx.getExternalFilesDir(null), "flights")
        val current = file
        Thread {
            val n = FlightRecovery.sweep(dir, skip = { it == current }) { upload(it) }
            onDone(n.size)
        }.start()
    }
}
