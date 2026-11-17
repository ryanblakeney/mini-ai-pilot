package com.ryan.dronerelay.pilot.core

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
)
