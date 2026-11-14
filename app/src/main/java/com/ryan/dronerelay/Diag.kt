package com.ryan.dronerelay

import android.app.ActivityManager
import android.content.Context
import android.os.Build
import android.util.Log
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import java.util.concurrent.LinkedBlockingQueue

/**
 * Diagnostics: every log line, every crash and the previous run's exit reason are sent over the tailnet to the lab server's log sink
 * (tools/logsink.py). Failed sends are kept in a file and resent next start. READ-ONLY: this never touches the aircraft.
 */
object Diag {
    private const val SINK = "http://100.115.127.16:8233/log"
    private val q = LinkedBlockingQueue<String>(5000)   // bounded: offer() drops when full instead of growing without limit
    private var spool: File? = null
    private var started = false

    fun init(ctx: Context) {
        if (started) return
        started = true
        spool = File(ctx.filesDir, "diag_spool.txt")
        val prev = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { t, e ->
            val msg = "CRASH in thread ${t.name}: " + Log.getStackTraceString(e)
            Log.e("DroneRelay", msg)
            spool?.appendText(msg.lines().joinToString("\n") { "$it" } + "\n")   // survives the process dying
            sendNow(msg)
            prev?.uncaughtException(t, e)
        }
        Thread { sender() }.also { it.isDaemon = true }.start()
        streamLogcat()
        val cfg = ctx.resources.configuration; val dm = ctx.resources.displayMetrics
        d("boot", "Drone Relay ${Build.MANUFACTURER} ${Build.MODEL} Android ${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT}) abi=${Build.SUPPORTED_ABIS.joinToString()}" +
            " screen=${cfg.screenWidthDp}x${cfg.screenHeightDp}dp sw=${cfg.smallestScreenWidthDp}dp density=${dm.density}")
        try { // why did the last run end? (each exit reported ONCE: remember the newest timestamp already sent)
            if (Build.VERSION.SDK_INT >= 30) {
                val am = ctx.getSystemService(Context.ACTIVITY_SERVICE) as ActivityManager
                val sp = ctx.getSharedPreferences("diag", Context.MODE_PRIVATE)
                val seen = sp.getLong("lastExitTs", 0L)
                val fresh = am.getHistoricalProcessExitReasons(ctx.packageName, 0, 5).filter { it.timestamp > seen }
                fresh.sortedBy { it.timestamp }.forEach { i ->
                    d("exit", "previous process: reason=${i.reason} status=${i.status} desc=${i.description} at ${i.timestamp}")
                    i.traceInputStream?.use { st -> d("exit-trace", printable(st.readBytes()).take(6000)) }
                }
                fresh.maxOfOrNull { it.timestamp }?.let { sp.edit().putLong("lastExitTs", it).apply() }
            }
        } catch (e: Throwable) { d("exit", "exit-info error ${e.message}") }
        try { // our own app's recent system log (includes native 'Fatal signal' lines and SDK errors)
            val p = Runtime.getRuntime().exec(arrayOf("logcat", "-d", "-t", "500", "-v", "threadtime"))
            val txt = p.inputStream.bufferedReader().readText()
            // drop our own tag: those lines were already streamed live, and re-sending them nests old dumps inside new ones
            val other = txt.lineSequence().filter { !it.contains("DroneRelay:") }.joinToString("\n")
            if (other.isNotBlank()) d("logcat", "---- last 500 lines (other tags) ----\n" + other.takeLast(60000))
        } catch (e: Throwable) { d("logcat", "logcat error ${e.message}") }
    }

    /** Native-crash traces are binary tombstone protos: keep readable runs (frames, lib names, abort messages) only. */
    internal fun printable(b: ByteArray): String {
        val txt = String(b, Charsets.UTF_8)
        if (txt.count { it == '\uFFFD' } * 20 < txt.length) return txt          // already text (Java/ANR traces)
        return Regex("[\\x20-\\x7E]{6,}").findAll(String(b, Charsets.ISO_8859_1)).joinToString("\n") { it.value }
    }

    /** Live stream of this app's own system log (errors/warnings and DJI/USB lines) so SDK-side events are visible as they happen. */
    private fun streamLogcat() {
        Thread {
            try {
                val p = Runtime.getRuntime().exec(arrayOf("logcat", "-T", "1", "-v", "threadtime"))
                p.inputStream.bufferedReader().forEachLine { l ->
                    if (!l.contains("DroneRelay:") && (l.contains(" E ") || l.contains(" W ") || l.contains("DJI") || l.contains("dji") ||
                                l.contains("USB") || l.contains("usb") || l.contains("ccessory") || l.contains("Fatal")))
                        q.offer("[sys] " + l.take(300))
                }
            } catch (e: Throwable) { d("logcat", "stream ended: ${e.message}") }
        }.also { it.isDaemon = true }.start()
    }

    fun d(tag: String, msg: String) {
        Log.d("DroneRelay", "$tag: $msg")
        q.offer("[$tag] $msg")
    }

    private fun post(text: String): Boolean = try {
        val c = URL(SINK).openConnection() as HttpURLConnection
        c.connectTimeout = 3000; c.readTimeout = 3000; c.requestMethod = "POST"; c.doOutput = true
        c.outputStream.use { it.write(text.toByteArray()) }
        val ok = c.responseCode == 200; c.disconnect(); ok
    } catch (e: Throwable) { false }

    private fun sendNow(msg: String) { post(msg) }

    private const val SPOOL_MAX = 1_000_000L        // bytes kept for the next run when the lab server is unreachable
    private const val OFFLINE_RETRY_MS = 30_000L    // after a failed post, do not touch the network again for this long

    private fun spoolAppend(text: String) {
        try {
            val f = spool ?: return
            if (f.length() > SPOOL_MAX) {               // keep the newest half: old noise goes first
                val keep = f.readBytes().let { it.copyOfRange(it.size - (SPOOL_MAX / 2).toInt(), it.size) }
                f.writeBytes(keep)
            }
            f.appendText(text + "\n")
        } catch (_: Throwable) {}
    }

    private fun sender() {
        // resend anything a previous run could not deliver (bounded: the spool is capped, see spoolAppend)
        try { spool?.takeIf { it.exists() && it.length() > 0 }?.let { f ->
            if (f.length() > 2 * SPOOL_MAX) f.writeBytes(f.readBytes().let { it.copyOfRange(it.size - SPOOL_MAX.toInt(), it.size) })
            if (post("---- spooled from previous run ----\n" + f.readText())) f.delete() } } catch (_: Throwable) {}
        var offlineUntil = 0L
        while (true) {
            val first = q.take()
            val batch = StringBuilder(first)
            Thread.sleep(300)
            while (true) { val n = q.poll() ?: break; batch.append('\n').append(n); if (batch.length > 200000) break }
            // Flying away from the lab network: every post would stall 3 s and the spool would fill with system-log noise.
            // While offline keep only OUR lines (drop "[sys]"), write them to the capped spool, and retry the network every 30 s.
            val now = System.currentTimeMillis()
            if (now < offlineUntil || !post(batch.toString())) {
                if (now >= offlineUntil) offlineUntil = now + OFFLINE_RETRY_MS
                spoolAppend(batch.lineSequence().filter { !it.startsWith("[sys]") }.joinToString("\n"))
            } else offlineUntil = 0L
        }
    }
}
