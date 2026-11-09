package com.ryan.dronerelay

import android.graphics.Bitmap

/** One snapshot of what the aircraft (real or simulated) is doing. Units: degrees, metres, m/s, percent. */
data class Telemetry(
    val tMs: Long,
    val source: String,
    val pitch: Double, val roll: Double, val yaw: Double,
    val lat: Double, val lon: Double, val altM: Double,
    val velN: Double, val velE: Double, val velD: Double,
    val batteryPct: Int, val gimbalPitch: Double,
    val flying: Boolean, val sats: Int,
)

/** Virtual-stick style command, each axis -1..+1 (same meaning as the remote's sticks). */
data class StickCmd(val roll: Float, val pitch: Float, val yaw: Float, val throttle: Float)

/**
 * The ONE interface the rest of the app talks to. The real aircraft (DjiLink) and the Unreal/AirSim simulator
 * (SimLink) both implement it, so the same perception + pilot + safety code runs against either.
 */
interface FlightLink {
    val name: String
    /** Connection status text for the screen. */
    var status: String
    var onTelemetry: ((Telemetry) -> Unit)?
    var onFrame: ((Bitmap) -> Unit)?
    var onLog: ((String) -> Unit)?
    fun connect()
    fun disconnect()
    /** Send a stick command. Returns false if this link refuses (commands disabled / not connected). */
    fun sendStick(cmd: StickCmd): Boolean
}
