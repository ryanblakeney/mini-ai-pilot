package com.ryan.dronerelay.pilot.ports

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.DepthFrame

/**
 * PILOT-CORE ports (step 2). These are THE seams: everything above them (route behaviour,
 * safety, predictor, future planners) is headless pure Kotlin; the headless runner
 * (`:pilot-runner`) and the phone app each implement these against their own transport
 * (SimLink socket / DJI SDK). Nothing in :pilot may reach past these interfaces at runtime.
 */

/**
 * One fused navigation snapshot in the local NED world frame (metres, origin = home fix):
 * x = north, y = east, z = down (down POSITIVE downward, same convention as [GridPose] and
 * the M5 grid). Velocities are world-frame NED; `yawDeg` is clockwise from north.
 * `tMs` is the LOCAL receive/produce time of this sample (never a remote clock — clock
 * skew tripped "telemetry lost" on the phone, 2026-11-15).
 */
data class RobotState(
    val tMs: Long,
    val north: Float, val east: Float, val down: Float,
    val velN: Float, val velE: Float, val velD: Float,
    val yawDeg: Float,
) {
    /** A state with any non-finite number is garbage and must never drive the aircraft. */
    val valid: Boolean
        get() = north.isFinite() && east.isFinite() && down.isFinite() &&
            velN.isFinite() && velE.isFinite() && velD.isFinite() && yawDeg.isFinite()
}

/** Where the aircraft is. Poll-style (the pilot loop runs at its own 20 Hz cadence). */
interface PoseSource {
    /** Latest fused state, or null while nothing valid has arrived yet. */
    fun latest(): RobotState?
}

/** What the aircraft sees. Metric depth per ray + confidence — the M5 `DepthFrame`. */
interface DepthSource {
    /** Latest depth frame, or null (no camera / depth not wired — e.g. the headless runner). */
    fun latest(): DepthFrame?
}

/** The only way to move the aircraft. Body-frame velocity (see [VelCmd]) + the two vertical verbs. */
interface CommandSink {
    /** Send one body-frame velocity command; false on transport failure (caller decides the fallback). */
    fun sendVel(cmd: VelCmd): Boolean

    /** Asynchronous: completion (ok, message) fires when the transport confirmed the request. */
    fun takeoff(done: (Boolean, String) -> Unit)
    fun land(done: (Boolean, String) -> Unit)
}

/**
 * Anything that proposes a velocity toward a goal: PLAN-3Da will implement this (grid-aware),
 * the runner's route behaviour is the step-0 stand-in, and any teleop/expert policy later too.
 * Inputs are already latency-compensated by the caller — a Planner must NOT second-guess them.
 * (The rolling map itself is `GridView`/`MemoryGrid` in pilot.map: MAP-1 implements it,
 * fed from [DepthSource] + [PoseSource].)
 */
interface Planner {
    val name: String
    fun plan(state: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float): VelCmd
}
