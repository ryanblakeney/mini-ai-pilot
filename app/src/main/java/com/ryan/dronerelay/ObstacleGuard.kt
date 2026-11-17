package com.ryan.dronerelay

/**
 * 0.13.23-field: "Obstacle slow-down/stop (relative guard)". ObstacleInfo.front/left/right are RELATIVE closeness (each frame is
 * normalised to its own depth range), so something is "close" in every frame whatever the real distance: on Ryan's 14:36 flight
 * the guard zeroed forward motion in 60 of 123 frames (slowed in 100) while the real nearest object was 8-20 m away.
 * In REAL autopilot flight (gate armed) the guard defaults OFF: no ObstacleInfo reaches the SafetyLayer and AvoidModifier is not
 * applied. Every other safety layer (speed caps, link/stick/battery/sats/altitude releases, fence if any) is untouched.
 * The simulator (gate not armed) keeps the guard exactly as before. Toggle: AUTOPILOT chooser.
 */
object ObstacleGuard {
    const val LABEL = "Obstacle slow-down/stop (relative guard)"
    const val DEFAULT_REAL = false
    const val LOG_OFF = "obstacle guard: OFF (relative guard disabled in real flight)"
    const val LOG_ON = "obstacle guard: ON (relative guard slows/stops forward motion near obstacles)"

    /** The obstacle info the safety layer / behaviours may see this tick. */
    fun effective(ob: ObstacleInfo?, realArmed: Boolean, guardOnReal: Boolean): ObstacleInfo? = if (realArmed && !guardOnReal) null else ob

    /** Whether [AvoidModifier] may run (the user's Avoid toggle AND the guard not disabled for real flight). */
    fun avoidActive(avoidToggle: Boolean, realArmed: Boolean, guardOnReal: Boolean): Boolean = avoidToggle && !(realArmed && !guardOnReal)

    fun engageLog(realArmed: Boolean, guardOnReal: Boolean): String? = if (!realArmed) null else if (guardOnReal) LOG_ON else LOG_OFF
}
