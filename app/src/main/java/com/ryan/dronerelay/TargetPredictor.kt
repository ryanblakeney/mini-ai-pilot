package com.ryan.dronerelay

/** A predicted 3-D target position at a planning horizon (world frame, metres). */
data class Target3D(val x: Double, val y: Double, val z: Double, val horizonMs: Long)

/**
 * Contract for predicting where the followed target will be. update() feeds world fixes (currently none — the
 * placeholder stores nothing real; a real estimator consumes bearing/range/range-rate fixes); predict() asks for
 * the state [horizonMs] ahead; lost = the fix stream has gone stale (the caller decides what stale means).
 * Ryan's RYAN-KF card replaces [HoldPositionPredictor]; nothing else is wired to this interface yet (TRK-1 spec:
 * the interface is the contract, no behaviour rewiring).
 */
interface TargetStatePredictor {
    fun update(px: Double, py: Double, pz: Double, nowMs: Long)
    fun predict(horizonMs: Long): Target3D?
    fun reset()
    val lost: Boolean
}

/** Placeholder: holds the last fix forever until [timeoutMs] of silence marks it lost. */
class HoldPositionPredictor(private val timeoutMs: Long = 5000) : TargetStatePredictor {
    private var x = Double.NaN; private var y = Double.NaN; private var z = Double.NaN
    private var lastMs = 0L
    override fun update(px: Double, py: Double, pz: Double, nowMs: Long) { x = px; y = py; z = pz; lastMs = nowMs }
    override fun predict(horizonMs: Long): Target3D? =
        if (lastMs == 0L) null else Target3D(x, y, z, horizonMs)
    override fun reset() { x = Double.NaN; y = Double.NaN; z = Double.NaN; lastMs = 0L }
    override val lost: Boolean get() = lastMs == 0L
}
