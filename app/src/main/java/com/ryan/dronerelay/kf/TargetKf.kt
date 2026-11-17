package com.ryan.dronerelay.kf

/**
 * RYAN-KF — 3-D constant-velocity Kalman predictor for the followed person.
 *
 * Types here are copied from `com.ryan.dronerelay.TargetPredictor` (dji-relay
 * commit 695a3b3) so the kit compiles stand-alone under `fpv.kf`; when the
 * implementation goes into the app it replaces `HoldPositionPredictor` behind
 * THAT interface (identical signatures — package rename only). Do not edit the
 * signatures — the tests compile against them (house rule: if a bar looks
 * wrong, note it on the RYAN-KF card, don't edit the tests).
 *
 * Measurement contract (KF_GUIDE.md): the filter only ever sees a 3-D fix in
 * metres — person position from tracker box centre + median Range estimate +
 * drone pose, expressed in a fixed local anchor frame (NED metres, the drone's
 * position when tracking locked on). Everything upstream of `update()` is
 * somebody else's card.
 */

/** A predicted 3-D target position at a planning horizon (world frame, metres). */
data class Target3D(val x: Double, val y: Double, val z: Double, val horizonMs: Long)

/**
 * Contract for predicting where the followed target will be. update() feeds
 * world fixes (xyz metres in the anchor frame, with the fix's timestamp);
 * predict() asks for the state horizonMs ahead of *now*; lost = the fix stream
 * has gone stale.
 *
 * Semantics frozen by the tests (details in KF_GUIDE.md):
 *  - predict(horizonMs) projects the filter from its last update out to
 *    now + horizonMs ("now" = the injected clock, see Kf.predictor); it
 *    returns null ONLY before the first fix and after reset() — never null
 *    just because the stream went quiet.
 *  - lost is true before any fix and once now - lastFixMs exceeds the
 *    configured timeout; a fresh update() re-arms the filter at the new
 *    position with reset velocity.
 * Ryan's RYAN-KF implementation replaces HoldPositionPredictor behind
 * com.ryan.dronerelay.TargetStatePredictor once the wall is green.
 */
interface TargetStatePredictor {
    fun update(px: Double, py: Double, pz: Double, nowMs: Long)
    fun predict(horizonMs: Long): Target3D?
    fun reset()
    val lost: Boolean
}

/**
 * Tuning knobs (guide default table): process noise from a walking accel
 * sigma, measurement sigma from box+depth noise, and the lost timeout that
 * matches the tracker's >= 10 s lost buffer.
 */
data class KfConfig(
    val sigmaAccelMps2: Double = 1.5,
    val sigmaFixM: Double = 0.3,
    val lostTimeoutMs: Long = 10_000,
)

/**
 * Factory the tests go through. [clock] is the "now" source — production uses
 * System.currentTimeMillis; the tests inject a virtual clock so a 10 s
 * occlusion gap runs in microseconds. After you implement the real filter
 * (e.g. CvKalmanPredictor.kt), repoint this factory at it — one line, that
 * flips the wall from red to green without touching the tests.
 */
object Kf {
    fun predictor(
        config: KfConfig = KfConfig(),
        clock: () -> Long = System::currentTimeMillis,
    ): TargetStatePredictor = CvKalmanPredictor(config, clock)
}
