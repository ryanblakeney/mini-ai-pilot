package com.ryan.dronerelay.world

import kotlin.math.roundToInt

/**
 * The VIZ-1 palette, exactly as locked in docs/APPVIZ_DESIGN.md decision 4.
 * Public colours are Int ARGB (0xFFrrggbb) because [WorldScene] batches carry int colours;
 * [ramp] returns the raw float triple when a caller wants it unpinned.
 *
 * Height mapping: h01 = (zMax - z) / (zMax - zMin) with NED z DOWN (higher above ground =
 * closer to zMin). The zMin/zMax running window is state and lives in [WorldScene], not here.
 */
object VizColors {

    /** float triple -> 0xFF ARGB int (the only colour encoding used by the batches). */
    fun argb(r: Double, g: Double, b: Double): Int {
        val rr = (r * 255.0).roundToInt().coerceIn(0, 255)
        val gg = (g * 255.0).roundToInt().coerceIn(0, 255)
        val bb = (b * 255.0).roundToInt().coerceIn(0, 255)
        return (0xFF shl 24) or (rr shl 16) or (gg shl 8) or bb
    }

    val BACKGROUND = argb(0.015, 0.015, 0.02)          // near-black
    val UNKNOWN = argb(0.42, 0.42, 0.45)               // frontier wireframe grey (no fill)
    val DRONE = argb(0.96, 0.96, 0.96)                 // white marker
    val TARGET = argb(0.78, 0.36, 0.30)                // muted red
    val PATH_CANDIDATE = argb(0.45, 0.45, 0.48)        // thin grey fan
    val PATH_CHOSEN = argb(0.15, 0.90, 0.35)           // bright green
    val PATH_BACKUP = argb(0.95, 0.55, 0.15)           // orange
    val GRID = argb(0.13, 0.13, 0.16)                  // ground grid
    val CLOUD_DEPTH = argb(0.0, 0.75, 0.75)            // depth-model points: teal
    val CLOUD_GT = DRONE                               // GT points: white
    val CLOUD_PARALLAX = argb(0.95, 0.92, 0.16)        // parallax: yellow
    // The design doc gives no triple for COLMAP blue; value chosen here, unused by V1 batches.
    val CLOUD_COLMAP = argb(0.25, 0.50, 0.95)

    /** RAMP stops (h01 -> rgb): slate → steel → grey → tan → terracotta. */
    val RAMP_H = floatArrayOf(0f, 0.35f, 0.55f, 0.75f, 1f)
    val RAMP_RGB = arrayOf(
        doubleArrayOf(0.20, 0.30, 0.48),   // slate        @ 0.00
        doubleArrayOf(0.36, 0.46, 0.60),   // steel blue   @ 0.35
        doubleArrayOf(0.55, 0.55, 0.58),   // grey         @ 0.55
        doubleArrayOf(0.72, 0.58, 0.44),   // tan          @ 0.75
        doubleArrayOf(0.80, 0.45, 0.33)    // terracotta   @ 1.00
    )

    /** Piecewise-linear ramp, h01 clamped to [0,1]. Returns a fresh [r,g,b] triple. */
    fun ramp(h01In: Float): DoubleArray {
        val h = h01In.toDouble().coerceIn(0.0, 1.0)
        var i = 0
        while (i < RAMP_H.size - 2 && h > RAMP_H[i + 1]) i++
        val lo = RAMP_H[i].toDouble(); val hi = RAMP_H[i + 1].toDouble()
        val t = if (hi == lo) 0.0 else (h - lo) / (hi - lo)
        val a = RAMP_RGB[i]; val b = RAMP_RGB[i + 1]
        return doubleArrayOf(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)
    }

    /** Height-ramp colour as ARGB int (what the cube batch carries). */
    fun rampArgb(h01: Float): Int { val c = ramp(h01); return argb(c[0], c[1], c[2]) }

    /** Trail fade: tail (0.10,0.10,0.12) at fade=0 -> white at fade=1. */
    fun trailArgb(fade: Float): Int {
        val f = fade.toDouble().coerceIn(0.0, 1.0)
        return argb(0.10 + 0.86 * f, 0.10 + 0.86 * f, 0.12 + 0.84 * f)
    }
}
