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
    data class State(val linked: Boolean, val engaged: Boolean, val recording: Boolean, val uploading: Boolean = false, val armed: Boolean = false) {
        /** Anything flight-related (not just uploads). */
        val flight get() = linked || engaged || recording || armed
    }
    enum class FgType { CONNECTED_DEVICE, DATA_SYNC }

    enum class Step { SEND_ZERO_AND_RELEASE, STOP_RECORDING, KICK_UPLOADS }

    /** Foreground service wanted (keeps the process + notification STOP alive). */
    fun serviceNeeded(s: State): Boolean = s.flight || s.uploading

    /** Foreground-service type(s) to declare at startForeground: flight -> connectedDevice, uploads -> dataSync (Android 14+ rule). */
    fun serviceTypes(s: State): Set<FgType> = buildSet { if (s.flight) add(FgType.CONNECTED_DEVICE); if (s.uploading || !s.flight) add(FgType.DATA_SYNC) }

    /** Notification line: uploads only -> "Uploading n files"; otherwise the flight status (plus the upload count if any). */
    fun notificationText(s: State, uploadsLeft: Int, flightStatus: String): String = when {
        !s.flight && s.uploading -> "Uploading $uploadsLeft files"
        s.uploading && uploadsLeft > 0 -> (flightStatus.ifEmpty { "Linked" }) + " - uploading $uploadsLeft files"
        else -> flightStatus
    }

    /** CPU wake lock only when work must continue with the screen off. */
    fun wakeLockNeeded(s: State): Boolean = s.engaged || s.armed || s.recording || s.uploading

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
