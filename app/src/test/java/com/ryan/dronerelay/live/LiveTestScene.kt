package com.ryan.dronerelay.live

import com.ryan.dronerelay.Telemetry
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/** Synthetic world for the live-map tests: flat ground at take-off level + an optional wall `wallX` metres north. Truth 1/z = A * disp + B. */
object LiveTestScene {
    const val A = 0.9f; const val B = 0.015f
    const val W = 448; const val H = 252

    fun tele(tMs: Long, alt: Double = 3.0, yaw: Double = 0.0, gimbal: Double = -10.0, north: Double = 0.0, velN: Double = 0.0,
             us: Double = alt, usUsed: Boolean = true, flying: Boolean = true): Telemetry =
        Telemetry(tMs, "test", 0.0, 0.0, yaw, 33.0 + north / 111_320.0, -97.0, alt, velN, 0.0, 0.0, 80, gimbal, flying, 14,
            homeLat = 33.0, homeLon = -97.0, homeSet = true, ultrasonicM = if (usUsed) us else Double.NaN, ultrasonicUsed = usUsed)

    /** Model output (disparity-like) for the aircraft at height [alt] pitched [gimbal] deg looking along [yaw]; wall at [wallX] metres north of home (NaN = none). */
    fun disparity(northM: Float, alt: Float, yawDeg: Float, gimbalDeg: Float, wallX: Float = Float.NaN, a: Float = A, b: Float = B): FloatArray {
        val fx = (W / 2.0 / Math.tan(Math.toRadians(LiveConfig().hFovDeg / 2))).toFloat(); val cx = W / 2f; val cy = H / 2f   // same camera as the mapper
        val psi = Math.toRadians(yawDeg.toDouble()); val bt = Math.toRadians(gimbalDeg.toDouble())
        val fxv = cos(psi) * cos(bt); val fyv = sin(psi) * cos(bt); val fzv = -sin(bt)
        val rx = -sin(psi); val ry = cos(psi); val rz = 0.0
        val dx = fyv * rz - fzv * ry; val dy = fzv * rx - fxv * rz; val dz = fxv * ry - fyv * rx
        val out = FloatArray(W * H)
        for (row in 0 until H) { val v = (row + 0.5f - cy) / fx
            for (col in 0 until W) { val u = (col + 0.5f - cx) / fx
                val x = u * rx + v * dx + fxv; val y = u * ry + v * dy + fyv; val z = u * rz + v * dz + fzv
                val inv = 1.0 / sqrt(x * x + y * y + z * z); val dn = x * inv; val dd = z * inv
                var slant = Double.POSITIVE_INFINITY
                if (dd > 0.01) slant = alt / dd                                              // ground (down positive)
                if (!wallX.isNaN() && dn > 0.02) slant = minOf(slant, (wallX - northM) / dn) // wall
                val planar = slant / sqrt(1.0 + u * u + v * v)
                val invZ = if (planar.isInfinite()) 0.002f else (1.0 / planar).toFloat()
                out[row * W + col] = (invZ - b) / a
            } }
        return out
    }
}
