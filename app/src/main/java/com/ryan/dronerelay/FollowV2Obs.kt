package com.ryan.dronerelay

/**
 * obs31 (v2 layout) builder — the EXACT deployed runtime observation, dims:
 *  0-23  polar proximity prox[i] = 1 - clip(clearance,0,3)/3 (see [OccMap.polarProximity])
 *  24    walker bearing error, rad (wrapped, relative to the nose) — RAW, no scaling
 *  25    walker range m / 10
 *  26    visible flag 1/0
 *  27    min(time_since_seen s, 10) / 10
 *  28    body vx m/s (forward+)      29 body vy m/s (right+)      30 z AGL m
 * Port of ppo_follow_v2._obs31 (L353) / follow_pilot.build_bc_obs (L662) with the physical scaling of K-09.
 */
object FollowV2Obs {
    const val DIM = 31

    fun build(
        prox: FloatArray,                       // exactly 24
        bearingErrRad: Float, rangeM: Float, visible: Boolean, tssS: Float,
        bodyVx: Float, bodyVy: Float, zAgl: Float,
    ): FloatArray {
        require(prox.size == 24) { "prox must be 24 bins" }
        val o = FloatArray(DIM)
        System.arraycopy(prox, 0, o, 0, 24)
        o[24] = bearingErrRad
        o[25] = rangeM / 10f
        o[26] = if (visible) 1f else 0f
        o[27] = minOf(tssS, 10f) / 10f
        o[28] = bodyVx; o[29] = bodyVy; o[30] = zAgl
        return o
    }
}

/**
 * The 3-frame policy stack — EXACT stack_frames semantics (export_v2_onnx.py L103, itself an exact copy of
 * bc_train_v2.stack_frames): x93 = [obs(t-2), obs(t-1), obs(t)] oldest-first, older slots ZERO when the
 * episode (engage) is shorter than 2 policy ticks. [reset] returns to the zero-padded episode start.
 */
class FrameStack {
    private var prev2 = FloatArray(FollowV2Obs.DIM)     // obs(t-2), zero-padded before the episode starts
    private var prev1 = FloatArray(FollowV2Obs.DIM)     // obs(t-1)

    fun reset() { prev2 = FloatArray(FollowV2Obs.DIM); prev1 = FloatArray(FollowV2Obs.DIM) }

    /** The x93 for THIS obs, then advance the roll (python: x = frames+[obs]; frames = (frames+[obs])[-2:]). */
    fun stackAndPush(obs: FloatArray): FloatArray {
        val x = FloatArray(3 * FollowV2Obs.DIM)
        System.arraycopy(prev2, 0, x, 0, FollowV2Obs.DIM)
        System.arraycopy(prev1, 0, x, FollowV2Obs.DIM, FollowV2Obs.DIM)
        System.arraycopy(obs, 0, x, 2 * FollowV2Obs.DIM, FollowV2Obs.DIM)
        prev2 = prev1; prev1 = obs
        return x
    }
}
