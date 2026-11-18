package com.ryan.dronerelay

import android.app.job.JobInfo
import android.app.job.JobParameters
import android.app.job.JobScheduler
import android.app.job.JobService
import android.content.ComponentName
import android.content.Context
import android.net.ConnectivityManager
import java.io.File
import java.util.concurrent.atomic.AtomicBoolean

/**
 * 0.13.19-field: the ONE owner of every upload (flight logs + frames). Process-wide (not the Activity, not a recording):
 * a single worker thread drains the disk-persisted [UploadQueue]; while FlightService runs the process stays alive, and when
 * the queue is blocked (no allowed network / server down) a JobScheduler job (network constraint, platform API, no
 * WorkManager dependency) resumes it later even after the app was closed or the process died. A new recording only kicks
 * the worker; nothing cancels an upload in progress. Settings "Upload frames on mobile data" (prefs relay/framesMobile,
 * default ON since Ryan's OK 2026-11-17).
 */
object Uploads {
    const val JOB_ID = 4713
    /** Recording in progress (never uploaded mid-write). Set by Recorder. */
    @Volatile var active: UploadQueue.Active = UploadQueue.Active.NONE
    /** Extra log sink (MainActivity shows it on screen while it is alive). */
    @Volatile var onLog: ((String) -> Unit)? = null
    private val busy = AtomicBoolean(false)
    /** Files still queued after the last scan/progress line (-1 = unknown yet). Drives the FlightService "Uploading n files". */
    @Volatile var left: Int = -1
    /** The service must run: the worker is busy or the queue is known non-empty (0.13.20-field: Samsung freezes background apps otherwise). */
    fun serviceWanted(): Boolean = busy.get() || left > 0
    fun busyNow(): Boolean = busy.get()
    @Volatile private var again = false
    @Volatile private var failedRuns = 0

    fun framesOnMobile(ctx: Context): Boolean = ctx.getSharedPreferences("relay", Context.MODE_PRIVATE).getBoolean("framesMobile", true)
    private fun anyNetwork(ctx: Context) = runCatching { (ctx.getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager).activeNetwork != null }.getOrDefault(false)
    private fun unmetered(ctx: Context) = runCatching { val cm = ctx.getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        cm.activeNetwork != null && !cm.isActiveNetworkMetered }.getOrDefault(false)

    private val leftRx = Regex("^upload queue: (\\d+) files left")
    private fun log(s: String) { leftRx.find(s)?.let { left = it.groupValues[1].toInt() }; Diag.d("upload", s); runCatching { onLog?.invoke(s) } }

    fun queue(ctx: Context): UploadQueue = UploadQueue(File(ctx.getExternalFilesDir(null), "flights"),
        uploadLog = { f -> Recorder.httpUpload(f) }, uploadFrame = { f, b -> Recorder.httpUploadFrame(f, b) },
        framesNetworkOk = { if (framesOnMobile(ctx)) anyNetwork(ctx) else unmetered(ctx) }, logsNetworkOk = { anyNetwork(ctx) }, onLog = { log(it) },
        liveSettleMs = if (live(ctx)) 1500L else 0L,
        uploadVideo = { f, b -> Recorder.httpUploadVideo(f, b) },
        videosNetworkOk = { if (videosOnMobile(ctx)) anyNetwork(ctx) else unmetered(ctx) })

    /** VID-1c: onboard video is huge compared to logs/frames — Wi-Fi (unmetered) only unless this toggle is ON (default OFF). */
    fun videosOnMobile(ctx: Context): Boolean = ctx.getSharedPreferences("relay", Context.MODE_PRIVATE).getBoolean("videosMobile", false)

    /** 0.15.6 (Ryan 2026-11-18: "live streaming this stuff if there's a connection instead of waiting until the flight lands"):
     *  frames go up DURING the recording. Settings "Live upload while flying" (prefs relay/liveUpload, default ON). */
    fun live(ctx: Context): Boolean = ctx.getSharedPreferences("relay", Context.MODE_PRIVATE).getBoolean("liveUpload", true)
    @Volatile private var lastLiveLogMs = 0L
    /** While recording: push the log-so-far (tiny, overwritten by the final one at the sink; never marked done) every 20 s,
     *  and kick the worker so settled frames stream up. Called once a second from the activity; never blocks. */
    fun liveTick(ctx: Context, activeLog: java.io.File?) {
        if (!live(ctx)) return
        kick(ctx)
        val f = activeLog ?: return
        val now = System.currentTimeMillis()
        if (now - lastLiveLogMs < 20_000L || !anyNetwork(ctx)) return
        lastLiveLogMs = now
        Thread({ runCatching { Recorder.httpUpload(f) } }, "live-log").also { it.isDaemon = true }.start()
    }

    /** Start the worker if idle; if it is running, make it re-scan before it exits. Never blocks the caller. */
    fun kick(ctx: Context) {
        val app = ctx.applicationContext
        if (!busy.compareAndSet(false, true)) { again = true; return }
        FlightService.start(app)            // 0.13.20-field: uploads run under the foreground service (dataSync) so the OS cannot freeze them
        Thread({ try { drain(app) } finally { busy.set(false) } }, "uploads").also { it.isDaemon = true }.start()
    }

    /** Synchronous drain (worker thread or the job's thread). Returns true if everything is up. */
    fun drainBlocking(ctx: Context): Boolean {
        if (!busy.compareAndSet(false, true)) { again = true; return true }   // the live worker owns it
        try { return drain(ctx.applicationContext) } finally { busy.set(false) }
    }

    private fun drain(ctx: Context): Boolean {
        while (true) {
            again = false
            val r = runCatching { queue(ctx).runOnce { active } }.getOrElse { log("upload queue error: ${it.javaClass.simpleName}"); UploadQueue.Result(0, 1, UploadQueue.Stop.SERVER) }
            when (r.stop) {
                UploadQueue.Stop.DONE, UploadQueue.Stop.NOTHING -> { failedRuns = 0; if (!again) { left = 0; cancelJob(ctx); return true } }
                UploadQueue.Stop.NO_NETWORK -> { schedule(ctx, 0L); return false }
                UploadQueue.Stop.SERVER -> { failedRuns++; schedule(ctx, UploadQueue.nextPassDelayMs(failedRuns)); return false }
            }
        }
    }

    /** Resume later even if the app is gone: network constraint per the toggle, plus a delay after server failures. */
    fun schedule(ctx: Context, delayMs: Long) { runCatching {
        val js = ctx.getSystemService(Context.JOB_SCHEDULER_SERVICE) as JobScheduler
        val net = if (framesOnMobile(ctx) || videosOnMobile(ctx)) JobInfo.NETWORK_TYPE_ANY else JobInfo.NETWORK_TYPE_UNMETERED
        js.schedule(JobInfo.Builder(JOB_ID, ComponentName(ctx, UploadJobService::class.java))
            .setRequiredNetworkType(net).setMinimumLatency(delayMs).setBackoffCriteria(30_000L, JobInfo.BACKOFF_POLICY_EXPONENTIAL).build())
    }.onFailure { Diag.d("upload", "job schedule failed: $it") } }

    private fun cancelJob(ctx: Context) { runCatching { (ctx.getSystemService(Context.JOB_SCHEDULER_SERVICE) as JobScheduler).cancel(JOB_ID) } }
}

/** JobScheduler entry: drains the queue on its own thread; the job is finished (and re-scheduled by [Uploads] if needed). */
class UploadJobService : JobService() {
    override fun onStartJob(p: JobParameters): Boolean {
        Thread({ val done = runCatching { Uploads.drainBlocking(this) }.getOrDefault(false); jobFinished(p, false); Diag.d("upload", "job pass done=$done") }, "upload-job").start()
        return true
    }
    override fun onStopJob(p: JobParameters): Boolean = true   // network went away mid-run: let the system retry
}
