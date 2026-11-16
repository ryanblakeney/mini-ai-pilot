package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Telemetry

/** Flight phases of the headless runner (pure decision state — the socket work lives in Main). */
enum class RunState { WAIT_TELEM, WAIT_FLY, FLY, LANDING, DONE }

/** Things that can end the run while the loop ticks. */
enum class RunEvent { NONE, TELEM_GAP, FLY_TIMEOUT, LAND_TIMEOUT, MAX_TIME }

/**
 * The headless flight state machine, factored out of [Main] so it is testable without sockets:
 * takeoff-wait, telemetry-gap watchdog, land-wait and the max-min cap are decided here;
 * Main executes the corresponding actions (zero-commands, land, exit codes).
 */
class RunnerStateMachine(
    val telemGapLimitMs: Long = 2_000L,
    val flyTimeoutMs: Long = 40_000L,
    val landTimeoutMs: Long = 40_000L,
    val maxRunMs: Long = 600_000L,
) {
    var state = RunState.WAIT_TELEM; private set
    var lastTelemMs = 0L; private set
    private var startedAt = -1L
    private var takeoffAt = -1L
    private var landAt = -1L

    /** Main calls this once after the first valid telemetry, having sent takeoff. */
    fun beginTakeoff(nowMs: Long) {
        if (state != RunState.WAIT_TELEM) return
        state = RunState.WAIT_FLY; startedAt = nowMs; takeoffAt = nowMs
    }

    fun beginLand(nowMs: Long) {
        if (state == RunState.LANDING || state == RunState.DONE) return
        state = RunState.LANDING; landAt = nowMs
    }

    /** Every fresh telemetry feeds the transitions (main thread only). */
    fun onTelemetry(t: Telemetry, nowMs: Long) {
        lastTelemMs = nowMs
        when (state) {
            RunState.WAIT_FLY -> if (t.flying && t.altM > 2.0) state = RunState.FLY
            RunState.LANDING -> if (!t.flying) state = RunState.DONE
            else -> Unit
        }
    }

    /** Called every 20 Hz tick; the first adverse condition wins. */
    fun tick(nowMs: Long): RunEvent {
        val flyingPhase = state == RunState.WAIT_FLY || state == RunState.FLY
        if (flyingPhase && lastTelemMs > 0L && nowMs - lastTelemMs > telemGapLimitMs) return RunEvent.TELEM_GAP
        if (state == RunState.WAIT_FLY && nowMs - takeoffAt > flyTimeoutMs) return RunEvent.FLY_TIMEOUT
        if (state == RunState.LANDING && nowMs - landAt > landTimeoutMs) return RunEvent.LAND_TIMEOUT
        if (flyingPhase && nowMs - startedAt > maxRunMs) return RunEvent.MAX_TIME
        return RunEvent.NONE
    }
}
