package com.ryan.dronerelay

import java.util.Locale

/**
 * 0.15.0-scale: the pure decision logic behind the two gimbal preset buttons. HARD SAFETY RULE: this is gimbal ONLY.
 * The preset path must never grow a stick / speed / altitude / flight-mode call; DjiLink.setGimbalPitch is the single
 * SDK call it can reach (dji.sdk.gimbal.Gimbal.rotate with an ABSOLUTE_ANGLE Rotation — MSDK 4.18 has no GimbalManager).
 */
object GimbalPresets {
    /**
     * 0.15.1: ONE fixed flight angle, used for training recordings AND for autopilot flight (Ryan 2026-11-18: "a preset
     * gimbal angle ... for training and then for flying"). -15 deg: with the Mini's ~41 deg vertical view the frame spans
     * +5 deg above the horizon to -35 deg below, so obstacles at flying height stay in view while the ground (metric
     * scale from height) fills the lower third. Autopilot sets it on start; the live map uses the MEASURED angle anyway.
     */
    const val FLIGHT_DEG: Int = -15
    /** The only two presets on this build, degrees pitch (0 = level, FLIGHT_DEG = the flight/training look). */
    val presets: List<Int> = listOf(0, FLIGHT_DEG)
    /** True when the measured gimbal pitch is more than 5 deg away from the flight angle (logged, shown on the HUD). */
    fun offFlightAngle(measuredDeg: Float?): Boolean = measuredDeg != null && measuredDeg.isFinite() && kotlin.math.abs(measuredDeg - FLIGHT_DEG) > 5f

    /** A press may only fire with a live aircraft link; otherwise nothing is sent and the buttons show "not linked". */
    fun enabled(linked: Boolean): Boolean = linked

    fun label(deg: Int, linked: Boolean = true): String =
        "Gimbal $deg\u00b0" + (if (linked) "" else " (not linked)")

    /** The recorder event info for a press (k:'e', e:"gimbal-preset"). */
    fun eventInfo(deg: Int): String = deg.toString()
}

/**
 * 0.15.0-scale: measured capture rates for the frames-summary event. The frames TARGET is 10 Hz in SCALE mode,
 * but the Fold 7 decode rate caps frames below that — the app LOGS this measured rate, never claims 10.
 */
object RateSummary {
    fun hz(count: Int, durationMs: Long): String =
        if (durationMs <= 0) "n/a" else String.format(Locale.US, "%.1f", count * 1000.0 / durationMs)

    fun summary(framesSaved: Int, teleLines: Int, durationMs: Long): String =
        "frames ${hz(framesSaved, durationMs)} Hz tele ${hz(teleLines, durationMs)} Hz"
}
