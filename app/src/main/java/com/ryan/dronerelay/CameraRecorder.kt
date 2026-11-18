package com.ryan.dronerelay

import java.io.File

/**
 * VID-1a: narrow seam over the drone's OWN onboard camera recording (DJI MSDK 4.18: dji.sdk.camera.Camera
 * + its MediaManager — all DJI-specific glue lives in DjiCamera.kt). Every method is completion-style:
 * an (ok, detail) result always arrives and nothing ever throws at the caller, so an unsupported API on
 * the Mavic Mini is an honest logged failure, never a crash.
 *
 * HARD SAFETY RULE: this interface may only ever expose camera-recording and file-listing operations.
 * No flight control, no gimbal, nothing else.
 */
interface DroneCameraOps {
    /** False on the simulator / while no real aircraft camera component exists. */
    fun available(): Boolean
    /** Camera.setMode(RECORD_VIDEO) + Camera.setFlatMode(VIDEO_NORMAL) — the VID-1 card prep steps. */
    fun prepareForVideo(done: (ok: Boolean, detail: String) -> Unit)
    fun startRecord(done: (ok: Boolean, detail: String) -> Unit)
    fun stopRecord(done: (ok: Boolean, detail: String) -> Unit)
    /** Subscribe to camera SystemState recording seconds (null = subscription unavailable, no cr seconds). */
    fun watchRecordingSeconds(onSeconds: (Int) -> Unit): (() -> Unit)?
    /** Newest video file on the drone's SD card (name null = not listable yet); detail is honest context. */
    fun newestVideoFile(done: (name: String?, detail: String) -> Unit)
    /** VID-1c: can this link PULL files from the drone at all (Camera.isMediaDownloadModeSupported)? False = say so plainly. */
    fun downloadSupported(): Boolean
    /** VID-1c: every video on the SD (flight left null; the screen matches flights itself). Empty list + honest detail on any failure. */
    fun listVideos(done: (clips: List<OnboardClip>, detail: String) -> Unit)
    /** VID-1c: fetch one clip into destDir (progress 0..100). Lands as <name>.part, renamed only when fully written. */
    fun downloadVideo(name: String, destDir: File, onProgress: (pct: Int) -> Unit, done: (ok: Boolean, detail: String) -> Unit)
}

/**
 * VID-1a: keeps the drone's onboard video in sync with EVERY app recording.
 * The app's [Recorder] lifecycle hooks call [start]/[stop] (auto-on-take-off, autopilot, Record button and
 * the app-swipe/destroy stops all funnel through Recorder, so every call site is covered by exactly one wiring).
 *
 * Sync logging for the lab (spec VID-1 features 1+2):
 *  - k:'e' "cam-rec-start" / "cam-rec-stop" events carrying phone time + the SDK result detail,
 *  - one k:'cr' line per SECOND while the drone camera records: {"k":"cr","t":phoneMs,"cam":recordingTimeInSeconds}
 *    (cam = -1 until the camera SystemState callback has delivered its first value — honest, never faked),
 *  - k:'e' "cam-rec-file" with the newest SD file name once MediaManager can list it (can lag the stop by seconds),
 *  - on ANY failure (SD missing/full, unsupported API, throw): exactly ONE clear log line + a k:'e' "cam-rec-fail"
 *    + a CHECKS item via [onProblem], and the app's own frame recording continues unaffected. At most ONE camera
 *    attempt per recording start — no retry spam.
 *  - simulator (no aircraft camera): skipped quietly — one log line per recording, zero further camera calls.
 *
 * Pure Kotlin: fake ops + injected clock + injected [schedule] make it JVM-unit-tested (no Android here).
 */
class CameraRecorder(
    private val ops: DroneCameraOps,
    private val log: (String) -> Unit = {},
    /** k:'e' into the CURRENT app recording (recorder.event). */
    private val event: (kind: String, info: String) -> Unit = { _, _ -> },
    /** k:'e' that may arrive after the recording closed (cam-rec-stop result, cam-rec-file): appends to that flight log. */
    private val lateEvent: (kind: String, info: String) -> Unit = { _, _ -> },
    /** raw JSON line sink while recording (recorder.live) — the k:'cr' cadence lines. */
    private val line: (String) -> Unit = {},
    /** Preflight CHECKS item text (MainActivity feeds Preflight.PfInputs.camProblem). */
    private val onProblem: (String) -> Unit = {},
    private val clock: () -> Long = { System.currentTimeMillis() },
    /** delayed work for the file listing (5 s / 15 s / 30 s after stop; tests run these manually). */
    private val schedule: (delayMs: Long, action: () -> Unit) -> Unit = { _, _ -> },
) {
    enum class State { Idle, Starting, Recording, Stopping, Failed }
    /** prefs "camrec" (default ON), kept in sync by MainActivity. */
    @Volatile var enabled = true
    @Volatile var state = State.Idle; private set
    @Volatile var lastCamSeconds = -1; private set   // -1 = no SystemState value yet

    private var generation = 0                       // a stale async callback from a previous recording is ignored
    private var lastCrMs = 0L
    private var unwatch: (() -> Unit)? = null
    private var lastFileName = ""
    private val fileDelaysMs = longArrayOf(5_000L, 15_000L, 30_000L)

    /** Called by Recorder.onRecordStarted (the app recording just opened its file). */
    fun start() {
        val g: Int
        synchronized(this) {
            if (state != State.Idle) return                     // at most ONE camera attempt per recording start
            lastCamSeconds = -1; lastFileName = ""
            if (!enabled) return                                // setting off: zero camera calls, zero lines
            if (!runCatching { ops.available() }.getOrDefault(false)) { log("drone camera recording skipped: no aircraft"); return }
            state = State.Starting
            g = ++generation
        }
        runCatching {
            ops.prepareForVideo { modeOk, modeDetail ->
                if (!isCurrent(g)) return@prepareForVideo       // the app recording already stopped: nothing to pair with
                if (!modeOk) return@prepareForVideo fail(g, "prepare video mode", modeDetail)
                runCatching {
                    ops.startRecord { ok, detail ->
                        if (!isCurrent(g)) return@startRecord
                        if (!ok) return@startRecord fail(g, "start", detail)
                        synchronized(this) { state = State.Recording; lastCrMs = clock() }
                        event("cam-rec-start", detail)
                        log("drone camera recording STARTED ($detail)")
                        unwatch = runCatching { ops.watchRecordingSeconds { s -> lastCamSeconds = s } }.getOrNull()
                        if (unwatch == null) log("drone camera: no SystemState subscription (cr lines report cam:-1)")
                    }
                }.onFailure { if (isCurrent(g)) fail(g, "start", "startRecordVideo threw ${it.javaClass.simpleName}: ${it.message}") }
            }
        }.onFailure { if (isCurrent(g)) fail(g, "prepare video mode", "setMode threw ${it.javaClass.simpleName}: ${it.message}") }
    }

    /** Called by Recorder.onRecordStopped while the flight log is still open. */
    fun stop() {
        val g: Int
        val was: State
        synchronized(this) {
            g = ++generation                                    // invalidates any in-flight start callback
            was = state
            if (was == State.Failed) { state = State.Idle; return }  // this recording failed: reset so the NEXT recording gets a fresh attempt
            if (was == State.Idle) return                       // off / skipped / never started: nothing to stop
            state = State.Stopping
            runCatching { unwatch?.invoke() }; unwatch = null
            if (was == State.Starting) log("drone camera start request still in flight when the app recording stopped (API may be unsupported)")
        }
        val finish: (Boolean, String) -> Unit = { ok, detail ->
            if (isCurrent(g)) {                                  // a newer recording already began: nothing to pair with
                synchronized(this) { state = State.Idle }
                if (was == State.Recording) {
                    if (ok) { lateEvent("cam-rec-stop", detail); log("drone camera recording STOPPED ($detail)") }
                    else { val m = "drone camera stop FAILED: $detail (the drone camera may still be recording)"; log(m); lateEvent("cam-rec-stop", "FAILED: $detail"); onProblem("stop failed: $detail") }
                    scheduleFileList()
                } else if (!ok) log("drone camera stop after incomplete start: $detail")
            }
        }
        runCatching { ops.stopRecord(finish) }.onFailure {
            if (!isCurrent(g)) return
            synchronized(this) { state = State.Idle }
            val m = "stopRecord threw ${it.javaClass.simpleName}: ${it.message}"
            if (was == State.Recording) { log("drone camera stop FAILED: $m"); lateEvent("cam-rec-stop", "FAILED: $m"); onProblem("stop failed: $m"); scheduleFileList() }
            else log("drone camera stop after incomplete start: $m")
        }
    }

    /** The app's 1 Hz driver calls this while recording; at most one k:'cr' line per second, only while the drone camera records. */
    fun tick(now: Long = clock()) {
        if (state != State.Recording) return
        if (now - lastCrMs < 1000) return
        lastCrMs = now
        line("""{"k":"cr","t":$now,"cam":$lastCamSeconds}""")
    }

    /** Exactly one honest failure line per recording: log + k:'e' + CHECKS item. The app's own recording is untouched. */
    private fun fail(g: Int, what: String, detail: String) {
        if (!isCurrent(g)) return
        synchronized(this) { state = State.Failed }
        log("drone camera $what FAILED: $detail — app frame recording continues")
        event("cam-rec-fail", "$what: $detail")
        onProblem("$what failed: $detail")
    }

    /** The SD listing usually shows the new file only seconds after stop: try 5 s, 15 s, 30 s; log the first name seen, once. */
    private fun scheduleFileList() {
        for (delay in fileDelaysMs) schedule(delay) {
            if (lastFileName.isNotEmpty()) return@schedule
            runCatching {
                ops.newestVideoFile { name, detail ->
                    if (name == null || name == lastFileName) return@newestVideoFile
                    lastFileName = name
                    lateEvent("cam-rec-file", "$name ($detail)")
                    log("drone camera file: $name ($detail)")
                }
            }
        }
    }

    private fun isCurrent(g: Int): Boolean = synchronized(this) { g == generation }
}
