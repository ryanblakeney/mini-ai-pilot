package com.ryan.dronerelay.pilot.predict

import com.ryan.dronerelay.pilot.ports.RobotState

/**
 * Constant-acceleration forward prediction: feed it the successive RAW states and give the
 * planner the state as it WILL be ~0.3 s from now, so command latency does not turn the
 * controller into a late replacer (the classic oscillation source).
 *
 * Card assumption: 0.3 s lead — tune later from the NS-N0 measured round-trip delay.
 * Model, per axis (NED, down positive):
 *   a  = clamp((v - v_prev) / dt_prev, +-MAX_ACCEL)   (skipped when dt is unusable)
 *   p' = p + v*L + 0.5*a*L^2
 *   v' = v + a*L                                     (|v'-v| <= MAX_ACCEL*L automatically —
 *                                                    that accel clamp IS the velocity-change cap)
 *   yaw unchanged (no yaw-rate channel on RobotState yet).
 */
class LatencyPredictor(val leadS: Float = 0.3f) {
    companion object {
        const val MAX_LEAD_S = 0.5f
        const val MAX_ACCEL = 3.0f      // m/s^2 per axis: above this it is sensor noise, not motion
        const val MAX_DT_MS = 500L      // a sample pair older than this says nothing about current accel
    }

    private val lead = leadS.coerceIn(0f, MAX_LEAD_S)
    private var prev: RobotState? = null

    fun reset() { prev = null }

    fun predict(s: RobotState): RobotState {
        if (!s.valid) return s                       // garbage never feeds forward
        val p = prev
        if (p == null || !p.valid) { prev = s; return s }   // first sample: passthrough
        prev = s

        val dtMs = s.tMs - p.tMs
        var aN = 0f; var aE = 0f; var aD = 0f
        if (dtMs > 0L && dtMs <= MAX_DT_MS) {        // guard: skip the accel estimate on dt<=0, stale pairs, non-finite
            val dt = dtMs / 1000f
            aN = ((s.velN - p.velN) / dt).coerceIn(-MAX_ACCEL, MAX_ACCEL)
            aE = ((s.velE - p.velE) / dt).coerceIn(-MAX_ACCEL, MAX_ACCEL)
            aD = ((s.velD - p.velD) / dt).coerceIn(-MAX_ACCEL, MAX_ACCEL)
            if (!aN.isFinite() || !aE.isFinite() || !aD.isFinite()) { aN = 0f; aE = 0f; aD = 0f }
        }
        val half = 0.5f * lead * lead
        return s.copy(
            north = s.north + s.velN * lead + aN * half,
            east = s.east + s.velE * lead + aE * half,
            down = s.down + s.velD * lead + aD * half,
            velN = s.velN + aN * lead,
            velE = s.velE + aE * lead,
            velD = s.velD + aD * lead,
        )
    }
}
