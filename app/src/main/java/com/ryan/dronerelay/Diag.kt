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
    private val q = LinkedBlockingQueue<String>()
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
        d("boot", "Drone Relay ${Build.MANUFACTURER} ${Build.MODEL} Android ${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT}) abi=${Build.SUPPORTED_ABIS.joinToString()}")
        try { // why did the last run end?
            if (Build.VERSION.SDK_INT >= 30) {
                val am = ctx.getSystemService(Context.ACTIVITY_SERVICE) as ActivityManager
                am.getHistoricalProcessExitReasons(ctx.packageName, 0, 3).forEach { i ->
                    d("exit", "previous process: reason=${i.reason} status=${i.status} desc=${i.description} at ${i.timestamp}")
                    i.traceInputStream?.use { s -> d("exit-trace", String(s.readBytes(), Charsets.UTF_8).take(6000)) }
                }
            }
        } catch (e: Throwable) { d("exit", "exit-info error ${e.message}") }
        try { // our own app's recent system log (includes native 'Fatal signal' lines and SDK errors)
            val p = Runtime.getRuntime().exec(arrayOf("logcat", "-d", "-t", "500", "-v", "threadtime"))
            val txt = p.inputStream.bufferedReader().readText()
            if (txt.isNotBlank()) d("logcat", "---- last 500 lines ----\n" + txt.takeLast(60000))
        } catch (e: Throwable) { d("logcat", "logcat error ${e.message}") }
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

    private fun sender() {
        // resend anything a previous run could not deliver
        try { spool?.takeIf { it.exists() && it.length() > 0 }?.let { f -> if (post("---- spooled from previous run ----\n" + f.readText())) f.delete() } } catch (_: Throwable) {}
        while (true) {
            val first = q.take()
            val batch = StringBuilder(first)
            Thread.sleep(300)
            while (true) { val n = q.poll() ?: break; batch.append('\n').append(n); if (batch.length > 200000) break }
            if (!post(batch.toString())) { try { spool?.appendText(batch.toString() + "\n") } catch (_: Throwable) {} }
        }
    }
}
