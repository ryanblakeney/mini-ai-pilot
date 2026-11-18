package com.ryan.dronerelay

import java.util.Locale

/**
 * 0.15.0-scale: the pure decision logic behind the two gimbal preset buttons. HARD SAFETY RULE: this is gimbal ONLY.
 * The preset path must never grow a stick / speed / altitude / flight-mode call; DjiLink.setGimbalPitch is the single
 * SDK call it can reach (dji.sdk.gimbal.Gimbal.rotate with an ABSOLUTE_ANGLE Rotation — MSDK 4.18 has no GimbalManager).
 */
object GimbalPresets {
    /** The only two presets on this build, degrees pitch (0 = level, -20 = slightly down: the scale-capture look). */
    val presets: List<Int> = listOf(0, -20)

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
