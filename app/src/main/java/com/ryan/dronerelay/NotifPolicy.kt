package com.ryan.dronerelay

/**
 * 0.13.23-field (Ryan 11-17: "spams notifications while uploading photos"). Pure policy for the ONE foreground-service
 * notification (fixed id) that carries flight status AND upload progress.
 *  - One notification, updated in place under a fixed id; LOW importance channel, no sound, no vibration, no heads-up,
 *    onlyAlertOnce. Nothing here can ever alert.
 *  - Posted on a STATE change (first post, flight <-> uploading); text-only changes ("Uploading n files" ticking down per file,
 *    flight status) are throttled to one update per [MIN_TEXT_INTERVAL_MS]. uploading -> idle ends the service (the notification
 *    is removed with it), nothing is posted per file, per batch or per upload pass.
 */
object NotifPolicy {
    const val ID = 4711
    const val CHANNEL = "flight_quiet"          // new id: an existing HIGH channel can never be lowered by the app
    const val OLD_CHANNEL = "flight"
    const val ALERT_CHANNEL = "flight_alerts"   // rare one-off events only (route done / autopilot holding), never uploads
    const val MIN_TEXT_INTERVAL_MS = 30_000L

    enum class Kind { FLIGHT, UPLOADING, IDLE }
    fun kind(s: AppLifecycle.State): Kind = if (s.flight) Kind.FLIGHT else if (s.uploading) Kind.UPLOADING else Kind.IDLE

    /** What the service notification looks like. The quiet flags are constants of the policy, asserted by tests. */
    data class Spec(val id: Int, val title: String, val text: String, val lowImportance: Boolean, val sound: Boolean,
                    val vibrate: Boolean, val headsUp: Boolean, val onlyAlertOnce: Boolean, val ongoing: Boolean)

    fun spec(kind: Kind, text: String) = Spec(ID, if (kind == Kind.FLIGHT) "Drone Relay is running" else "Drone Relay is uploading",
        text.ifEmpty { "Tap to open. STOP gives control back to the remote." }, lowImportance = true, sound = false, vibrate = false,
        headsUp = false, onlyAlertOnce = true, ongoing = true)

    fun shouldPost(prevKind: Kind?, kind: Kind, prevText: String?, text: String, lastPostMs: Long, nowMs: Long): Boolean =
        kind != Kind.IDLE && (prevKind == null || kind != prevKind || (text != prevText && nowMs - lastPostMs >= MIN_TEXT_INTERVAL_MS))

    /** Stateful wrapper used by FlightService (and the tests): feed it the state each second, it returns a Spec only when a post is due. */
    class Governor {
        private var prevKind: Kind? = null; private var prevText: String? = null; private var lastPostMs = 0L
        var posts = 0; private set
        fun tick(s: AppLifecycle.State, text: String, nowMs: Long): Spec? {
            val k = kind(s)
            if (!shouldPost(prevKind, k, prevText, text, lastPostMs, nowMs)) { if (k == Kind.IDLE) reset(); return null }
            prevKind = k; prevText = text; lastPostMs = nowMs; posts++
            return spec(k, text)
        }
        fun reset() { prevKind = null; prevText = null }
    }
}
