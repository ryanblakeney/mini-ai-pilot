package com.ryan.dronerelay

import java.util.Locale

/**
 * 0.15.7 (Ryan 2026-11-18: "all units on the app ... should be American for me"): DISPLAY conversion only.
 * Everything inside the app (telemetry, safety, planner, recordings, training data) stays metric; only text on screen changes.
 */
object Units {
    const val FT_PER_M = 3.28084
    const val MPH_PER_MS = 2.23694
    /** VID-1: what units the screen shows, stated in the recording's k:'ov' header so the lab renderer (VID-2)
     *  draws flight info in the SAME units the pilot saw. Display only — recordings stay metric inside. */
    const val DISPLAY = "ft/mph"
    fun ft(m: Double): Double = m * FT_PER_M
    fun mph(ms: Double): Double = ms * MPH_PER_MS
    fun degF(c: Double): Double = c * 9.0 / 5.0 + 32.0
    /** "12 ft" (whole feet). */
    fun dist(m: Double): String = if (m.isFinite()) String.format(Locale.US, "%.0f ft", ft(m)) else "-- ft"
    /** "4.5 mph". */
    fun speed(ms: Double): String = if (ms.isFinite()) String.format(Locale.US, "%.1f mph", mph(ms)) else "-- mph"
    /** Signed vertical speed "+2.2 mph". */
    fun vspeed(ms: Double): String = if (ms.isFinite()) String.format(Locale.US, "%+.1f mph", mph(ms)) else "-- mph"
    fun temp(c: Double): String = if (c.isFinite()) String.format(Locale.US, "%.0f°F", degF(c)) else "--°F"
}
