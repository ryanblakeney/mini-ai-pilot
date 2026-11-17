package com.ryan.dronerelay.kf

/**
 * The red wall: every method TODOs so the kit compiles and the tests are RED
 * for the right reason. Don't patch this file — create your own class (e.g.
 * CvKalmanPredictor.kt), implement it per KF_GUIDE.md, and repoint
 * Kf.predictor() at it.
 */
class PlaceholderKf(
    private val config: KfConfig = KfConfig(),
    private val clock: () -> Long = System::currentTimeMillis,
) : TargetStatePredictor {

    override fun update(px: Double, py: Double, pz: Double, nowMs: Long) =
        TODO("RYAN-KF steps 1-2: state [x,y,z,vx,vy,vz]; first fix initialises (v=0); then F(dt) predict + K update, Q from sigmaAccelMps2, R = sigmaFixM^2, dt from timestamps. See KF_GUIDE.md")

    override fun predict(horizonMs: Long): Target3D? =
        TODO("RYAN-KF step 2: extrapolate from last fix to (clock.now - lastFixMs) + horizonMs; null only before first fix / after reset; must handle horizon up to 1500 ms and never return NaN. See KF_GUIDE.md")

    override fun reset() =
        TODO("RYAN-KF step 1: clear state; predict()==null and lost==true until the next fix. See KF_GUIDE.md")

    override val lost: Boolean
        get() = TODO("RYAN-KF step 4: clock() - lastFixMs > lostTimeoutMs (default 10 s). See KF_GUIDE.md")
}
