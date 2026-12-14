package com.ryan.dronerelay

/**
 * K-18 kill switch: the hard "anything unhealthy -> stop NOW" gate evaluated at the TOP of every pilot
 * tick while engaged, BEFORE any behaviour runs. Pure logic, JVM-tested; the Pilot only feeds it numbers.
 *
 * Triggers (card K-18): vision frame older than 300 ms (the camera chain died), battery at/below 15%
 * (the -1 "unknown" reading never triggers), a remote stick outside its 0.10 deadband (a human grabbed
 * the radio — the relay must get out of the way), or the stop button pressed.
 */
class KillConfig(
    val frameAgeMaxMs: Long = 300L,
    val battPct: Int = 15,
    val rcDeadband: Float = 0.10f,
)

object KillSwitch {
    private const val REASON_PILOT_STOP = "stop button"
    private const val REASON_PILOT_RC = "rc stick"

    /** First hit wins; null = healthy. nowMs is kept in the signature for traceability of the evaluation tick. */
    fun evaluate(
        nowMs: Long, frameAgeMs: Long, batteryPct: Int, rcMaxAbsStick: Float, stopPressed: Boolean,
        cfg: KillConfig = KillConfig(),
    ): String? {
        if (stopPressed) return "$REASON_PILOT_STOP pressed"
        if (frameAgeMs > cfg.frameAgeMaxMs) return "vision frame ${frameAgeMs} ms stale (>${cfg.frameAgeMaxMs})"
        if (batteryPct in 0..cfg.battPct) return "battery ${batteryPct}% <= ${cfg.battPct}%"
        if (rcMaxAbsStick > cfg.rcDeadband)
            return "$REASON_PILOT_RC ${String.format(java.util.Locale.US, "%.2f", rcMaxAbsStick)} outside deadband"
        return null
    }

    /** Keeps pilot-intent classification next to evaluate()'s reason strings — the two must stay in sync (stop() must cancel RTH for pilot-initiated kills only). */
    fun isPilotIntent(reason: String): Boolean = reason.startsWith(REASON_PILOT_STOP) || reason.startsWith(REASON_PILOT_RC)
}
