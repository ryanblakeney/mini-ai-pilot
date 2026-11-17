package com.ryan.dronerelay

/** A predicted 3-D target position at a planning horizon (world frame, metres). */
data class Target3D(val x: Double, val y: Double, val z: Double, val horizonMs: Long)

/**
 * Contract for predicting where the followed target will be. update() feeds
 * world fixes (3-D metres in the fixed anchor frame, with the fix's timestamp);
 * predict() asks for the state [horizonMs] ahead of *now*; lost = the fix
 * stream has gone stale. Semantics (KF_GUIDE.md): predict() returns null ONLY
 * before the first fix and after reset(); lost clears on a fresh fix.
 *
 * [CvTargetPredictor] is the implementation (RYAN-KF card); the placeholder
 * HoldPositionPredictor is deleted as part of that handoff.
 */
interface TargetStatePredictor {
    fun update(px: Double, py: Double, pz: Double, nowMs: Long)
    fun predict(horizonMs: Long): Target3D?
    fun reset()
    val lost: Boolean
}

/**
 * RYAN-KF handoff: the 6-state constant-velocity Kalman predictor behind the
 * app interface. Delegates to [com.ryan.dronerelay.kf.CvKalmanPredictor] and
 * maps the kf-frame Target3D to the app Target3D (identical fields).
 * Production clock = System.currentTimeMillis; KfConfig holds the tuning
 * knobs (sigmaAccelMps2, sigmaFixM, lostTimeoutMs).
 */
class CvTargetPredictor(
    config: com.ryan.dronerelay.kf.KfConfig = com.ryan.dronerelay.kf.KfConfig(),
    clock: () -> Long = System::currentTimeMillis,
) : TargetStatePredictor {
    private val kf = com.ryan.dronerelay.kf.CvKalmanPredictor(config, clock)
    override fun update(px: Double, py: Double, pz: Double, nowMs: Long) =
        kf.update(px, py, pz, nowMs)
    override fun predict(horizonMs: Long): Target3D? =
        kf.predict(horizonMs)?.let { Target3D(it.x, it.y, it.z, it.horizonMs) }
    override fun reset() = kf.reset()
    override val lost: Boolean
        get() = kf.lost
}
