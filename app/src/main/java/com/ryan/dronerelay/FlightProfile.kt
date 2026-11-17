package com.ryan.dronerelay

import kotlin.math.sqrt

/**
 * 0.13.18-field autopilot speed profiles (OUR caps, app-side: under virtual stick the Mini's own C/N/S switch does not govern
 * app commands, so nothing is mirrored to the aircraft). Picked in the AUTOPILOT chooser, remembered, default NORMAL;
 * a change applies at once (SafetyLayer config + route speeds + real-flight caps).
 *
 * Cruise-speed rule (one rule for every profile): the profile sets the cruise speed. A waypoint speed only lowers it when
 * it was explicitly set BELOW the editor's drop-in default ([RouteEditor.NEW_WP_SPEED] = 0.7 m/s); default or higher
 * waypoint speeds fly at the profile cap. Never refused, only clamped.
 *
 * Approach: speed toward a waypoint = min(cruise, kP x distance, sqrt(2 x [BRAKE_MPS2] x (distance - reach))) so the aircraft
 * starts braking v^2/2a before the point; the arrival radius grows with cruise speed ([reachM]) so Sport cannot overshoot
 * and oscillate around a 1 m gate.
 */
enum class FlightProfile(val label: String, val maxH: Float, val maxV: Float, val maxYaw: Float,
                         val accelH: Float, val accelV: Float, val accelYaw: Float) {
    CINEMATIC("Cinematic", 1.0f, 0.5f, 15f, 0.4f, 0.3f, 20f),   // gentle ramps: smooth starts and stops
    NORMAL("Normal", 3.0f, 1.0f, 30f, 1.5f, 1.0f, 60f),
    SPORT("Sport", 8.0f, 2.0f, 60f, 2.0f, 1.5f, 120f);

    companion object {
        const val BRAKE_MPS2 = 2.0f
        val DEFAULT = NORMAL
        fun fromName(s: String?): FlightProfile = values().firstOrNull { it.name == s } ?: DEFAULT

        /** Cruise for a leg (see the class doc). NaN / non-positive waypoint speed = use the cap. */
        fun cruise(p: FlightProfile, wpSpeed: Float): Float =
            if (wpSpeed.isNaN() || wpSpeed <= 0f || wpSpeed >= RouteEditor.NEW_WP_SPEED) p.maxH else minOf(wpSpeed, p.maxH)

        /** Arrival radius: 0.25 m per m/s of cruise, never below the legacy 1 m gate (Normal 1 m, Sport 2 m). */
        fun reachM(cruise: Float): Float = maxOf(RouteLimits.REACH_M, 0.25f * cruise)

        /** "Close enough for GPS" radius scales with it (legacy 2.5 m). */
        fun nearM(cruise: Float): Float = maxOf(RouteLimits.NEAR_M, reachM(cruise) + 1.5f)

        /** Braking distance v^2/2a. */
        fun brakeDistM(v: Float): Float = v * v / (2f * BRAKE_MPS2)

        /** Highest speed that still stops by the arrival radius from [distM] away. */
        fun brakeSpeed(distM: Float, reach: Float): Float = sqrt(2f * BRAKE_MPS2 * maxOf(0f, distM - reach))
    }

    /** SafetyLayer config for this profile (no horizontal fence in real autopilot: DJI's own limits are the backstop). */
    fun safetyConfig(maxRadiusM: Float): SafetyConfig = SafetyConfig(maxHoriz = maxH, maxUp = maxV, maxDown = maxV, maxYaw = maxYaw,
        accelHoriz = accelH, accelVert = accelV, accelYaw = accelYaw, maxRadiusM = maxRadiusM)
}
