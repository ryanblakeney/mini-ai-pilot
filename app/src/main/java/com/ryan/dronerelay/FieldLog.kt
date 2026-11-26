package com.ryan.dronerelay

import java.io.BufferedWriter
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone

/**
 * FIELD TEST log pipeline. One CSV per test session under <external files>/fieldlog/
 * (FT_<UTC>_<test>.csv), header + one line per tick, plus a one-line JSON summary appended to FT_summary.jsonl.
 * Files live in the app-scoped external dir so they survive an app kill; size-capped rotation at 5 MB per file
 * (a new part file with the same header is opened when the cap is hit). Key events are mirrored through
 * [onEvent] (MainActivity wires that to Diag, which streams to the lab sink on :8233).
 *
 * Plain java.io.File only — no Android types — so the pipeline is testable on the JVM.
 */
class FieldLog(private val dir: File, private val onEvent: (String) -> Unit = {}) {
    companion object {
        const val HEADER = "t_ms,test,phase,battery,rtt_ms,video_fps,depth_fps,detect_fps,gimbal_deg," +
            "vx_cmd,vy_cmd,yaw_cmd,vx_meas,vy_meas,agl,lat,lon,gate,flags"
        const val MAX_FILE_BYTES = 5_000_000L          // rotate at 5 MB per file
    }

    private val stamp = SimpleDateFormat("yyyyMMdd'T'HHmmss'Z'", Locale.US).apply { timeZone = TimeZone.getTimeZone("UTC") }
    private var w: BufferedWriter? = null
    private var file: File? = null
    private var test = "idle"
    private var baseName = ""
    private var part = 0
    @Volatile var ticks = 0; private set
    private var lastWarnMs = 0L

    /** Open FT_<UTC>_<test>.csv (creating dir + writing the header proves the log dir is writable). */
    fun start(test: String): File? = try {
        dir.mkdirs()
        close()
        this.test = test
        baseName = "FT_${stamp.format(Date())}_$test"
        part = 0
        openPart()
        onEvent("field log: ${file?.name}")
        file
    } catch (e: Throwable) { onEvent("field log FAILED to open: ${e.message}"); null }

    private fun openPart(): Boolean = try {
        val name = if (part == 0) "$baseName.csv" else "${baseName}_p$part.csv"
        val f = File(dir, name)
        w = f.bufferedWriter()
        w?.write(HEADER); w?.write("\n")
        w?.flush()
        file = f
        true
    } catch (e: Throwable) { onEvent("field log open failed: ${e.message}"); w = null; false }

    fun tick(tMs: Long, phase: String, battery: Int, rttMs: Long?, videoFps: Float, depthFps: Float, detectFps: Float,
             gimbalDeg: Double, vxCmd: Float, vyCmd: Float, yawCmd: Float, vxMeas: Float, vyMeas: Float,
             aglM: Double, lat: Double, lon: Double, gate: String, flags: String) {
        val rtt = rttMs?.toString() ?: ""
        line("$tMs,$test,${clean(phase)},$battery,$rtt,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.7f,%.7f,${clean(gate)},${clean(flags)}"
            .format(videoFps, depthFps, detectFps, gimbalDeg, vxCmd, vyCmd, yawCmd, vxMeas, vyMeas, aglM, lat, lon))
    }

    /** Raw line escape hatch (summary events inside the CSV use it too). Commas inside fields are stripped. */
    fun line(s: String) {
        val writer = w ?: return
        try {
            writer.write(s); writer.write("\n")
            ticks++
            val f = file
            if (ticks % 10 == 0 || ticks < 5) writer.flush()          // a kill loses at most ~10 lines
            if (f != null && f.length() > MAX_FILE_BYTES) rotate()
        } catch (e: Throwable) {
            val now = System.currentTimeMillis()
            if (now - lastWarnMs > 5000) { lastWarnMs = now; onEvent("field log write failed: ${e.javaClass.simpleName}") }
        }
    }

    private fun rotate() {
        try { w?.flush(); w?.close() } catch (_: Throwable) {}
        part++
        onEvent("field log rotated to part $part (5 MB cap)")
        openPart()
    }

    /** Append the one-line JSON summary for this session to FT_summary.jsonl and close the CSV. */
    fun finish(summaryJson: String): File? {
        val f = file
        try { w?.flush(); w?.close() } catch (_: Throwable) {}
        w = null
        if (f != null) {
            try {
                File(dir, "FT_summary.jsonl").appendText(summaryJson + "\n")
                onEvent("field log saved: ${f.name} (${f.length() / 1024} KB, $ticks ticks) + summary line")
            } catch (e: Throwable) { onEvent("field summary append failed: ${e.message}") }
        }
        return f
    }

    /** Close an abandoned CSV without a summary (teardown / activity destroy). */
    fun close() { try { w?.flush(); w?.close() } catch (_: Throwable) {}; w = null }

    private fun clean(s: String): String = s.replace(',', ';').replace('\n', ' ')
}
