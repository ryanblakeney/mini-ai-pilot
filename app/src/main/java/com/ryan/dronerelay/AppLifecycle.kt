package com.ryan.dronerelay

/**
 * 0.13.19-field (Ryan: "everything keeps working when the app is not on screen"). Pure lifecycle decisions, JVM-tested;
 * MainActivity / FlightService apply them.
 *  - Leaving the screen is NOT a stop: flying, recording (log + frames), vision, PC link, uploads, DJI link all carry on.
 *  - FlightService (foreground, persistent notification with STOP) runs whenever the aircraft is linked or anything is in progress;
 *    it holds the CPU wake lock only while something is flying, recording or uploading (light otherwise).
 *  - Real stops are only: STOP (screen / notification / volume keys on screen), stick takeover, the safety auto-releases,
 *    and the user swiping the app away / force stop ([onTaskRemoved]).
 */
object AppLifecycle {
    data class State(val linked: Boolean, val engaged: Boolean, val recording: Boolean, val uploading: Boolean = false)

    enum class Step { SEND_ZERO_AND_RELEASE, STOP_RECORDING, KICK_UPLOADS }

    /** Foreground service wanted (keeps the process + notification STOP alive). */
    fun serviceNeeded(s: State): Boolean = s.linked || s.engaged || s.recording || s.uploading

    /** CPU wake lock only when work must continue with the screen off. */
    fun wakeLockNeeded(s: State): Boolean = s.engaged || s.recording || s.uploading

    /** App goes to the background: nothing stops; the service must be up if anything is linked or running. */
    fun onLeaveScreen(s: State): Set<String> = buildSet {
        if (s.engaged) add("keep flying current mode")
        if (s.recording) add("keep recording same file")
        add("keep pc link (own watchdog)")
        add("keep uploads")
        if (serviceNeeded(s)) add("start service")
    }

    /** Back on screen: reattach the UI to the running state. Never re-arm, never restart a recording, never re-engage. */
    fun onReturn(s: State): Set<String> = buildSet { add("reattach ui"); if (s.linked) add("keep service") }

    /** User swiped the app away / force stop: leave the aircraft safe (zero + release = it hovers), close the recording, queue persists on disk. */
    fun onTaskRemoved(s: State): List<Step> = buildList {
        if (s.engaged) add(Step.SEND_ZERO_AND_RELEASE)
        if (s.recording) add(Step.STOP_RECORDING)
        add(Step.KICK_UPLOADS)
    }
}
