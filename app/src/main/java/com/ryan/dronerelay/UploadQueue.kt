package com.ryan.dronerelay

import java.io.File

/**
 * 0.13.19-field: ONE persistent upload queue for everything that goes to the lab sink: flight logs (flights/<flight>.jsonl)
 * and REC-1 frames (flights/frames/<flight>/<frame>.jpg).
 *
 * The queue state IS the disk: a file is "queued" until a server confirmation is recorded in a manifest
 * ([JSONL_MANIFEST] in flights/, [MANIFEST] in each frame dir: one file name per line, appended ONLY after the sink answered
 * 200). So the queue survives app switches, new recordings, process death and reboots without any extra state, and a new
 * recording only ADDS files. Re-sending a file is harmless: the sink (tools/logsink.py, POST /file?name=..[&flight=..]) just
 * rewrites the same bytes at the same path, so this stays compatible with the deployed sink. Nothing here ever deletes a
 * local file; a delete is only possible for confirmed files ([deletable]).
 *
 * [runOnce]: logs first (oldest first), then frames (oldest flight first, names ascending), skipping the files being recorded
 * right now. After a batch it re-scans, so files added during the upload go up in the same run. Before each file the network
 * policy is asked (Wi-Fi / unmetered unless frames are allowed on mobile data; logs are tiny and always allowed). A failed
 * file is retried with backoff; if it still fails the run stops and the owner reschedules. Progress: "upload queue: n files
 * left", at most every [logEveryMs]. Pure Kotlin, JVM-tested.
 */
class UploadQueue(
    private val flightsDir: File,
    private val uploadLog: (File) -> Boolean,
    private val uploadFrame: (File, String) -> Boolean,
    private val framesNetworkOk: () -> Boolean,
    private val logsNetworkOk: () -> Boolean = { true },
    private val onLog: (String) -> Unit = {},
    private val sleep: (Long) -> Unit = { Thread.sleep(it) },
    private val clock: () -> Long = { System.currentTimeMillis() },
    private val retryDelaysMs: List<Long> = listOf(1_000L, 4_000L),
    private val logEveryMs: Long = 10_000L,
    /** 0.15.6 LIVE: frames of the recording in progress go up too once they are this old (fully written). 0 = old behaviour. */
    private val liveSettleMs: Long = 0L,
    /** VID-1c: drone onboard video (flights/videos/<flight>/<clip>) — uploaded LAST, the files are large. */
    private val uploadVideo: (File, String) -> Boolean = { _, _ -> false },
    /** VID-1c: videos ride Wi-Fi only unless Ryan flips the toggle (files are large). */
    private val videosNetworkOk: () -> Boolean = { true },
) {
    companion object {
        const val MANIFEST = ".uploaded"
        const val JSONL_MANIFEST = ".uploaded_logs"
        /** Between runs after a server failure: 30 s, 1, 2, 4, then every 8 min. */
        fun nextPassDelayMs(failedPasses: Int): Long = 30_000L shl (failedPasses - 1).coerceIn(0, 4)
    }

    enum class Kind { LOG, FRAME, VIDEO }
    data class Item(val kind: Kind, val base: String, val file: File)
    enum class Stop { DONE, NO_NETWORK, SERVER, NOTHING }
    data class Result(val uploaded: Int, val left: Int, val stop: Stop)

    /** What is being recorded right now (never uploaded mid-write): the log file name and the frame dir name. */
    data class Active(val logName: String?, val frameBase: String?) { companion object { val NONE = Active(null, null) } }

    private val framesRoot get() = File(flightsDir, "frames")
    /** VID-1c: downloaded drone clips wait here, one dir per matched flight ("unmatched" when no log names the clip). */
    private val videosRoot get() = File(flightsDir, "videos")

    private fun readSet(f: File): Set<String> = runCatching { f.readLines().map { it.trim() }.filter { it.isNotEmpty() }.toSet() }.getOrDefault(emptySet())
    fun confirmedLogs(): Set<String> = readSet(File(flightsDir, JSONL_MANIFEST))
    fun confirmedFrames(dir: File): Set<String> = readSet(File(dir, MANIFEST))

    @Synchronized private fun confirm(it: Item) {
        if (it.kind == Kind.LOG) File(flightsDir, JSONL_MANIFEST).appendText(it.file.name + "\n")
        else File(it.file.parentFile!!, MANIFEST).appendText(it.file.name + "\n")
    }

    /** Everything not yet confirmed: logs first, then frames. */
    fun pending(active: Active = Active.NONE): List<Item> {
        val out = ArrayList<Item>()
        val okLogs = confirmedLogs()
        flightsDir.listFiles()?.filter { it.isFile && it.name.endsWith(".jsonl") && it.name != active.logName && it.name !in okLogs }
            ?.sortedBy { it.name }?.forEach { out += Item(Kind.LOG, it.nameWithoutExtension, it) }
        val now = clock()
        framesRoot.listFiles()?.filter { it.isDirectory && (it.name != active.frameBase || liveSettleMs > 0) }?.sortedBy { it.name }?.forEach { d ->
            val done = confirmedFrames(d)
            val live = d.name == active.frameBase
            d.listFiles()?.filter { it.isFile && it.name.endsWith(".jpg") && it.name !in done && it.length() > 0 &&
                    (!live || now - it.lastModified() >= liveSettleMs) }?.sortedBy { it.name }
                ?.forEach { out += Item(Kind.FRAME, d.name, it) }
        }
        // VID-1c: videos last (big files must never starve logs/frames). ".part-*" staging dirs and dot files are invisible here.
        videosRoot.listFiles()?.filter { it.isDirectory && !it.name.startsWith(".") }?.sortedBy { it.name }?.forEach { d ->
            val done = confirmedFrames(d)
            d.listFiles()?.filter { it.isFile && !it.name.startsWith(".") && !it.name.endsWith(".part") && it.length() > 0 && it.name !in done }
                ?.sortedBy { it.name }?.forEach { out += Item(Kind.VIDEO, d.name, it) }
        }
        return out
    }

    /** True only for a file the server has confirmed (the ONLY files a cleanup may ever delete). */
    fun deletable(f: File): Boolean {
        if (f.name.endsWith(".jsonl")) return f.name in confirmedLogs()
        val dir = f.parentFile ?: return false
        return f.name in confirmedFrames(dir)
    }

    private fun send(it: Item): Boolean = runCatching { when (it.kind) {
        Kind.LOG -> uploadLog(it.file)
        Kind.FRAME -> uploadFrame(it.file, it.base)
        Kind.VIDEO -> uploadVideo(it.file, it.base)     // base = flight dir name ("unmatched" when no log names the clip)
    } }.getOrDefault(false)
    private fun netOk(it: Item) = runCatching { when (it.kind) {
        Kind.LOG -> logsNetworkOk()
        Kind.FRAME -> framesNetworkOk()
        Kind.VIDEO -> videosNetworkOk()
    } }.getOrDefault(false)

    /** Upload until nothing is left, the network policy says wait, or the server keeps failing. [active] is re-read every batch. */
    fun runOnce(active: () -> Active = { Active.NONE }): Result {
        var n = 0; var lastLog = 0L; var announced = false
        while (true) {
            val batch = pending(active())
            if (batch.isEmpty()) {
                if (announced) onLog("upload queue: 0 files left ($n uploaded)")
                return Result(n, 0, if (n == 0) Stop.NOTHING else Stop.DONE)
            }
            if (!announced) { announced = true; lastLog = clock(); onLog("upload queue: ${batch.size} files left") }
            for ((k, it) in batch.withIndex()) {
                val left = batch.size - k
                if (!netOk(it)) { onLog("upload queue: $left files left (waiting for Wi-Fi)"); return Result(n, left, Stop.NO_NETWORK) }
                var ok = send(it)
                for (d in retryDelaysMs) { if (ok) break; sleep(d); if (!netOk(it)) break; ok = send(it) }
                if (!ok) { onLog("upload queue: $left files left (server not reachable, will retry)"); return Result(n, left, Stop.SERVER) }
                confirm(it); n++
                val now = clock()
                if (now - lastLog >= logEveryMs) { lastLog = now; onLog("upload queue: ${left - 1} files left") }
            }
        }
    }
}
