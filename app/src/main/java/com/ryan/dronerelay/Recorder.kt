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

    /** FOLD7-PERF: grid-stage timing line (INT-1 "st" vocabulary, see MainActivity stageSink) — gated on recording like every other line. */
    fun stageLine(json: String) { line(json) }

    fun telemetry(t: Telemetry) {
        if (!recording || t.tMs - lastTele < 90) return   // ~10 Hz is plenty
        lastTele = t.tMs
        line("""{"k":"t","t":${t.tMs},"pitch":${t.pitch},"roll":${t.roll},"yaw":${t.yaw},"lat":${t.lat},"lon":${t.lon},"alt":${t.altM},"vn":${t.velN},"ve":${t.velE},"vd":${t.velD},"batt":${t.batteryPct},"gimbal":${t.gimbalPitch},"flying":${t.flying},"sats":${t.sats},"mode":"${t.flightMode}"}""")
    }
    fun command(now: Long, mode: String, proposed: VelCmd, sent: VelCmd, why: List<String>) {
        if (!recording) return
        line("""{"k":"c","t":$now,"mode":"$mode","pf":${proposed.fwd},"pr":${proposed.right},"pd":${proposed.down},"py":${proposed.yawRate},"sf":${sent.fwd},"sr":${sent.right},"sd":${sent.down},"sy":${sent.yawRate},"why":"${why.joinToString(";")}"}""")
    }
    fun sticks(lx: Float, ly: Float, rx: Float, ry: Float) {
        if (!recording) return
        line("""{"k":"s","t":${System.currentTimeMillis()},"lx":$lx,"ly":$ly,"rx":$rx,"ry":$ry}""")
    }
    fun event(kind: String, info: String) { line("""{"k":"e","t":${System.currentTimeMillis()},"e":"$kind","i":"${info.replace("\"", "'")}"}""") }
    @Volatile private var lastVoxelMs = 0L
    /** 1 Hz 3D voxel-world snapshot (confirmed occupied voxel centres [n,e,u]) for study & 3D social video renders.
     *  v3d cadence is now ~1.05 s: the DepthCloudMapper gates the snapshot itself at 1 Hz (tMs - lastSnapMs >= 1000),
     *  replacing the old per-frame snapshot that this 950 ms Recorder gate then had to catch up with. */
    fun voxelMap(now: Long, posN: Float, posE: Float, zAgl: Float, yawDeg: Float, flatNeu: FloatArray) {
        if (!recording || flatNeu.isEmpty() || now - lastVoxelMs < 950L) return
        lastVoxelMs = now
        val sb = StringBuilder(flatNeu.size * 7 + 80)
        sb.append("""{"k":"v3d","t":$now,"pos":[""").append(fmt2(posN)).append(',').append(fmt2(posE)).append(',').append(fmt2(zAgl))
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
    private fun fmt2(v: Float): String = String.format(java.util.Locale.US, "%.2f", v)

    /** Dev bench FC-simulator lifecycle: start / start-fail / stop with SDK latency, for the plant model. */
    fun simEvent(kind: String, latencyMs: Long, detail: String) { line("""{"k":"sim","t":${System.currentTimeMillis()},"kind":"$kind","latencyMs":$latencyMs,"detail":"${detail.replace("\"", "'")}"}""") }

    private fun upload(f: File): Boolean = try {
        val c = URL("http://100.115.127.16:8233/file?name=${f.name}").openConnection() as HttpURLConnection
        c.connectTimeout = 4000; c.readTimeout = 8000; c.requestMethod = "POST"; c.doOutput = true
        c.outputStream.use { it.write(f.readBytes()) }
        val ok = c.responseCode == 200; c.disconnect(); ok
    } catch (e: Exception) { false }
}
