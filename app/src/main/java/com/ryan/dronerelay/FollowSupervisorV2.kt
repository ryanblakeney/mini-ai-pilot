package com.ryan.dronerelay

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * The deterministic V2 altitude+gimbal supervisor — a faithful port of FollowPilotV2
 * (follow_pilot_v2.py, K-26), the 3-state machine that OWNS vz and gimbal pitch while the learned policy
 * owns [vx_body, vy_body, yaw_rate] (ppo_follow_v2.step_policy: the DETERMINISTIC truth_act emits vz+pitch).
 *
 *   FOLLOW          z_tgt = AGL_CRUISE (2.134 m = 7 ft AGL)
 *        | d_h < PIVOT_TRIGGER_D (3.0) -> HOVER_PIVOT   (transition happens on the tick, action = pivot's)
 *   HOVER_PIVOT     z_tgt = Z_CLIMB_PIVOT (2.7); climb away so the walker passes UNDER (safe overpass)
 *        | d_h > SCAN_EXIT_D (3.5) -> LEVEL_AND_SCAN   (hysteresis; the transition tick still acts PIVOT,
 *        |                                                exactly like the python fall-through)
 *   LEVEL_AND_SCAN  hold for SCAN_DWELL_S (0.5 s) at cruise target, then FOLLOW
 *
 *   pitch_cmd = clip(deg(atan2(TORSO_Z - z, max(d_h, 1e-6))), -90, 0)   (follow_pilot_v2._track_pitch)
 *   vz        = clip(1.5 * (z_tgt - z), -1, 1)                          (Z_GAIN=1.5, VZ_CAP=1.0)
 *
 * The gimbal is slew-limited HERE (the phone has no FC slew): actual tracks the target at GIMBAL_SLEW
 * (75 deg/s, twin_follow_env_v2 L65/L184-188) and is always within [-90, 0].
 */
class FollowSupervisorV2 {

    enum class State { FOLLOW, HOVER_PIVOT, LEVEL_AND_SCAN }

    var state = State.FOLLOW; private set
    var scanLeftS = 0f; private set
    /** The slew-lagged gimbal angle actually sent (starts level, like the twin). */
    var gimbalActualDeg = 0f; private set

    class Out(val vz: Float, val gimbalTargetDeg: Float, val gimbalActualDeg: Float, val state: State)

    fun reset() { state = State.FOLLOW; scanLeftS = 0f; gimbalActualDeg = 0f }

    /**
     * One supervisor tick. dt normally 0.25 s (the V2 DT contract); the gimbal slew uses the same dt.
     * dHoriz = horizontal drone->walker distance m, zAgl = current AGL m. Returns the vz (UP positive)
     * and gimbal pitch target/actual. Python fall-through semantics: entering PIVOT (or SCAN) acts with the
     * NEW state's z target on the same tick; PIVOT->SCAN acts with the PIVOT z target on its transition tick.
     */
    fun step(dHoriz: Float, zAgl: Float, dt: Float, searchTssS: Float = 0f): Out {
        val d = max(dHoriz, 0f)
        val searching = searchTssS >= SEARCH_START_S
        var climbing = false
        if (searching) {
            state = State.FOLLOW
            scanLeftS = 0f
        } else {
            when (state) {
                State.FOLLOW -> if (d < PIVOT_TRIGGER_D) { state = State.HOVER_PIVOT; climbing = true }
                State.HOVER_PIVOT -> { if (d > SCAN_EXIT_D) { state = State.LEVEL_AND_SCAN; scanLeftS = SCAN_DWELL_S }; climbing = true }
                State.LEVEL_AND_SCAN -> { scanLeftS -= dt; if (scanLeftS <= 0f) state = State.FOLLOW }
            }
        }
        val zTgt = when (state) {
            State.HOVER_PIVOT -> Z_CLIMB_PIVOT
            State.LEVEL_AND_SCAN -> if (climbing) Z_CLIMB_PIVOT else AGL_CRUISE   // pivot->scan transition tick: pivot's z_tgt
            State.FOLLOW -> AGL_CRUISE
        }
        val vz = (Z_GAIN * (zTgt - zAgl)).coerceIn(-VZ_CAP, VZ_CAP)
        val pitch = if (searching) {
            // Active vertical gimbal search sweep (-6° horizon <-> -48° down) while spinning to re-acquire lost target
            val phase = ((searchTssS - SEARCH_START_S) / SEARCH_GIMBAL_PERIOD_S) * (2.0 * Math.PI)
            (SEARCH_GIMBAL_MID_DEG + SEARCH_GIMBAL_AMP_DEG * sin(phase)).toFloat().coerceIn(GIMBAL_MIN, GIMBAL_MAX)
        } else {
            (Math.toDegrees(atan2((TORSO_Z - zAgl).toDouble(), max(d.toDouble(), 1e-6)))).toFloat()
                .coerceIn(GIMBAL_MIN, GIMBAL_MAX)
        }
        // gimbal slew exactly like the twin flight controller (twin_follow_env_v2 step): clip to +-75*dt
        val maxStep = (GIMBAL_SLEW * dt)
        gimbalActualDeg = (gimbalActualDeg + (pitch - gimbalActualDeg).coerceIn(-maxStep, maxStep)).coerceIn(GIMBAL_MIN, GIMBAL_MAX)
        return Out(vz, pitch, gimbalActualDeg, state)
    }

    companion object {
        const val AGL_CRUISE = 2.134f          // twin_follow_env_v2 L58 (7 ft)
        const val Z_CLIMB_PIVOT = 2.7f         // twin_follow_env_v2 L60
        const val VZ_CAP = 1.0f                // twin_follow_env_v2 L61
        const val Z_GAIN = 1.5f                // follow_pilot_v2 L46 (FPV_Z_GAIN default)
        const val GIMBAL_MIN = -90.0f; const val GIMBAL_MAX = 0.0f          // twin_follow_env_v2 L64
        const val GIMBAL_SLEW = 75.0f          // twin_follow_env_v2 L65
        const val PIVOT_TRIGGER_D = 3.0f       // twin_follow_env_v2 L67
        const val SCAN_EXIT_D = 3.5f           // twin_follow_env_v2 L68
        const val SCAN_DWELL_S = 0.5f          // twin_follow_env_v2 L69
        const val TORSO_Z = 1.2f               // twin_follow_env_v2 L74
        const val SEARCH_START_S = 2.5f        // start active gimbal sweep after 2.5 s unseen
        const val SEARCH_GIMBAL_MID_DEG = -27f // center of [-48°, -6°] sweep
        const val SEARCH_GIMBAL_AMP_DEG = 21f  // ±21° -> -6° (far) to -48° (close/underneath)
        const val SEARCH_GIMBAL_PERIOD_S = 5.0f
    }
}
