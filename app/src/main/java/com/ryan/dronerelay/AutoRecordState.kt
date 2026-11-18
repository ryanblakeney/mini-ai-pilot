package com.ryan.dronerelay

/**
 * Auto-record ownership state machine. auto = per-flight recording owned by this class
 * (started on the first flying sample, stopped [landingDelayMs] after the first ground sample);
 * manual = user-owned via the Record button, never started or stopped by this class.
 * Pure Kotlin with an injectable clock so the state machine is unit-testable without Android.
 */
class AutoRecordState(
    private val nowMs: () -> Long = { System.currentTimeMillis() },
    private val isRecording: () -> Boolean,
    private val start: () -> Unit,
    private val stop: () -> Unit,
    private val onLog: (String) -> Unit = {},
    private val landingDelayMs: Long = 4000,
    private val staleLinkMs: Long = 10_000,
) {
    /** True while THIS state machine owns the running recording. */
    var autoRec = false; private set
    private var manual = false        // the current recording was started by the user, not here
    private var airSince: Long? = null // tMs of the first flying sample of this flight
    private var groundSince = 0L
    private var lastTeleTMs = 0L      // t.tMs of the most recent sample
    private var lastTelemWallMs = 0L  // nowMs() when telemetry last arrived

    /** Feed every telemetry sample here: start on takeoff, stop after landing. */
    fun autoRecord(t: Telemetry) {
        lastTelemWallMs = nowMs(); lastTeleTMs = t.tMs
        if (t.flying) {
            airSince = airSince ?: t.tMs; groundSince = 0L
            if (!autoRec && !manual && !isRecording()) { start(); autoRec = true }
        } else if (autoRec) {
            if (groundSince == 0L) groundSince = t.tMs
            else if (t.tMs - groundSince > landingDelayMs) stopFlight("landed")
        }
    }

    /** Call periodically: ends an auto-recording when telemetry stopped arriving (link loss, upload gap). */
    fun watchdog() {
        if (autoRec && lastTelemWallMs > 0 && nowMs() - lastTelemWallMs > staleLinkMs) stopFlight("no telemetry")
    }

    /** onPause hookup. 0.13.19-field (Ryan): an app switch must NOT stop or split the recording; it keeps the same file. */
    fun pause() { /* intentionally nothing: recording continues in FlightService */ }

    /** Link swapped: stop what we own and forget everything so the next link starts clean. */
    fun reset() {
        if (autoRec) stopFlight("link switched")
        manual = false; autoRec = false; airSince = null; groundSince = 0L; lastTeleTMs = 0L; lastTelemWallMs = 0L
    }

    /** 0.15.6: the AUTOPILOT started the recorder: it behaves like an auto recording (stops after landing), not a manual one.
     *  (0.15.x bug: it was marked manual, so it ran on after landing until Ryan pressed Record.) */
    fun autopilotStarted() { manual = false; autoRec = true; groundSince = 0L }

    /** The Record button started the recorder: it belongs to the user now. */
    fun manualStarted() { manual = true; autoRec = false }

    /** The Record button stopped the recorder (possibly mid-flight): clear auto state so it does not go stale. */
    fun manualStopped() {
        if (autoRec) onLog("auto-record stopped manually")
        autoRec = false; manual = false; airSince = null; groundSince = 0L
    }

    private fun stopFlight(why: String) {
        stop()
        val a = airSince
        if (a != null) onLog("flight recorded ${((lastTeleTMs - a) / 1000)}s ($why)")
        airSince = null; groundSince = 0L; autoRec = false
    }
}
