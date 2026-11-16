package com.ryan.dronerelay.pilot.core

/**
 * The pilot-loop snapshot ROUTE mode needs — the pure subset of the app's Observation
 * (which carries perception Track types and stays in app). Fields are used identically.
 */
data class RouteObservation(val tele: Telemetry?, val nowMs: Long, val northM: Float, val eastM: Float, val headingDeg: Float)
