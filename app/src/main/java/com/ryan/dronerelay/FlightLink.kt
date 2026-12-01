package com.ryan.dronerelay

import android.graphics.Bitmap
import kotlin.math.hypot

/** One snapshot of what the aircraft (real or simulated) is doing. Units: degrees, metres, m/s, percent. */
data class Telemetry(
    val tMs: Long,
    val source: String,
    val pitch: Double, val roll: Double, val yaw: Double,
    val lat: Double, val lon: Double, val altM: Double,
    val velN: Double, val velE: Double, val velD: Double,
    val batteryPct: Int, val gimbalPitch: Double,
    val flying: Boolean, val sats: Int,
    val homeLat: Double = 0.0, val homeLon: Double = 0.0, val homeSet: Boolean = false,
    val goingHome: Boolean = false, val flightMode: String = "", val motorsOn: Boolean = false,
    val visionPos: Boolean = false,
    val ultrasonicM: Double = Double.NaN,
)

/**
 * Velocity command in the AIRCRAFT BODY frame: fwd (+ forward) m/s, right (+ right) m/s, down (+ down) m/s, yawRate (+ clockwise) deg/s.
 * The sim trains in a north/east/down world frame; [Geo.nedToBody] converts using the heading, so the link always gets body-frame numbers.
 */
data class VelCmd(val fwd: Float, val right: Float, val down: Float, val yawRate: Float) {
    val horiz: Float get() = hypot(fwd, right)
    companion object { val ZERO = VelCmd(0f, 0f, 0f, 0f) }
}

/**
 * The ONE interface the rest of the app talks to. The real aircraft (DjiLink) and the Unreal/AirSim simulator
 * (SimLink) both implement it, so the same perception + pilot + safety code runs against either.
 */
interface FlightLink {
    val name: String
    var status: String
    var onTelemetry: ((Telemetry) -> Unit)?
    var onFrame: ((Bitmap) -> Unit)?
    var onLog: ((String) -> Unit)?
    /** Remote-controller stick deflections (-1..1): leftX, leftY, rightX, rightY. May never fire on some aircraft. */
    var onSticks: ((Float, Float, Float, Float) -> Unit)?
    fun connect()
    fun disconnect()
    /** Take command of the aircraft (virtual stick on). From now on the remote's sticks may be ignored until [disableControl]. */
    fun enableControl(done: (Boolean, String) -> Unit)
    /** Give the aircraft back to the remote's sticks. Always safe to call. */
    fun disableControl()
    /** Send one velocity command. Returns false if this link is not in control. */
    fun sendVel(cmd: VelCmd): Boolean
    /**
     * Take command using GROUND-frame velocity semantics for the PC link (roll=north, pitch=east on the real FC).
     * Default: same as [enableControl] (links without a ground frame behave identically).
     */
    fun enableControlGround(done: (Boolean, String) -> Unit) = enableControl(done)
    /**
     * Send one world NORTH/EAST/DOWN velocity (m/s, down positive, yaw deg/s clockwise) as the PC link commands it.
     * Default: not supported -> false (the PC link then releases control rather than flying blind).
     */
    fun sendGroundVel(vn: Float, ve: Float, vd: Float, yawRate: Float): Boolean = false
    /**
     * K-18: command the camera/gimbal to an ABSOLUTE pitch in degrees (0 = level, -90 = straight down;
     * implementations clip to [-90, 0] and NEVER touch yaw/roll). Read-back flows through Telemetry.gimbalPitch.
     * Default false = this link has no gimbal write path (the sim echoes instead).
     */
    fun setGimbalPitch(deg: Float): Boolean = false
    fun takeoff(done: (Boolean, String) -> Unit)
    fun land(done: (Boolean, String) -> Unit)
    fun goHome(done: (Boolean, String) -> Unit)
    fun cancelGoHome(done: (Boolean, String) -> Unit)
}

object Geo {
    /** World north/east/down velocity -> body forward/right/down using heading (degrees clockwise from north). */
    fun nedToBody(vn: Float, ve: Float, vd: Float, headingDeg: Float): Triple<Float, Float, Float> {
        val h = Math.toRadians(headingDeg.toDouble())
        val c = Math.cos(h).toFloat(); val s = Math.sin(h).toFloat()
        return Triple(vn * c + ve * s, -vn * s + ve * c, vd)
    }
    /** Body forward/right -> world north/east. */
    fun bodyToNe(fwd: Float, right: Float, headingDeg: Float): Pair<Float, Float> {
        val h = Math.toRadians(headingDeg.toDouble())
        val c = Math.cos(h).toFloat(); val s = Math.sin(h).toFloat()
        return Pair(fwd * c - right * s, fwd * s + right * c)
    }
    /** Metres north/east of (lat0,lon0) to (lat,lon); flat-earth, fine for < 1 km. */
    fun northEast(lat0: Double, lon0: Double, lat: Double, lon: Double): Pair<Float, Float> {
        val n = (lat - lat0) * 111_320.0
        val e = (lon - lon0) * 111_320.0 * Math.cos(Math.toRadians(lat0))
        return Pair(n.toFloat(), e.toFloat())
    }
}
