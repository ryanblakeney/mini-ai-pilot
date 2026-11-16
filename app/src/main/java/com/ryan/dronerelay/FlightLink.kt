package com.ryan.dronerelay

import android.graphics.Bitmap
import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.core.VelCmd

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
    fun takeoff(done: (Boolean, String) -> Unit)
    fun land(done: (Boolean, String) -> Unit)
    fun goHome(done: (Boolean, String) -> Unit)
    fun cancelGoHome(done: (Boolean, String) -> Unit)
}
