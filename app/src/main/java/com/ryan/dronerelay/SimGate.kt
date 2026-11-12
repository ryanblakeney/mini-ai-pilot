package com.ryan.dronerelay

/**
 * FC-sim stick gate for the props-off bench. Fail-closed by design.
 *
 * DJI's flight-controller-internal simulator ([dji.sdk.flightcontroller.Simulator]) is the only
 * sanctioned way to exercise the virtual-stick path without motors. This gate records whether a
 * simulator START has been CONFIRMED by the SDK callback; until then the real-aircraft send path
 * must refuse virtual-stick commands, so a bench build can never move the real aircraft with the
 * sim toggle off. [permitStick] is the single decision function DjiLink uses — never true by default.
 */
class SimGate {
    /** True only after the SDK confirms the FC simulator actually started. Never true by default. */
    @Volatile var simConfirmed: Boolean = false; private set

    /** Wall-clock ms of the last confirmed start (0 = never). Diagnostics only, not the gate. */
    @Volatile var simStartedMs: Long = 0L; private set

    /** Called only from the SDK's success callback for Simulator.start(). */
    fun confirmStarted(nowMs: Long) { simStartedMs = nowMs; simConfirmed = true }

    /** Called on stop (whatever the SDK reports) and on any doubt. Fail closed. */
    fun confirmStopped() { simConfirmed = false }

    /** The gate DjiLink consults on every stick send: both the confirmed FC sim AND armed control. */
    fun permitStick(simConfirmed: Boolean, controlOn: Boolean): Boolean = simConfirmed && controlOn

    companion object {
        /** Static view of the exact same decision (unit tests target this entry point). */
        fun permitStick(simConfirmed: Boolean, controlOn: Boolean): Boolean = simConfirmed && controlOn
    }
}
