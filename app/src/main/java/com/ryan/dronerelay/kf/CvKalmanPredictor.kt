package com.ryan.dronerelay.kf

import kotlin.math.abs
import kotlin.math.min

/**
 * RYAN-KF steps 1-4: 6-state constant-velocity Kalman filter for the followed
 * person (state [x, y, z, vx, vy, vz], metres / m/s), per KF_GUIDE.md.
 *
 * Hand-rolled linear algebra only (house rule: no matrix dependency). dt comes
 * from measurement timestamps, never a guessed frame rate. During a fix gap the
 * filter coasts: [predict] extrapolates mean-only from the last fix and never
 * returns null once initialised. A fresh update after more than
 * [KfConfig.lostTimeoutMs] of silence re-arms the filter at zero velocity.
 *
 * Semantics (frozen by TargetKfTest):
 *  - [predict] is null ONLY before the first fix and after [reset].
 *  - [lost] = never fixed, or clock() - lastFixMs > lostTimeoutMs.
 *  - Non-finite fixes are ignored entirely (state and lastFixMs untouched).
 */
class CvKalmanPredictor(
    private val config: KfConfig = KfConfig(),
    private val clock: () -> Long = System::currentTimeMillis,
) : TargetStatePredictor {

    private var initialized = false
    private var lastFixMs = 0L
    private val x = DoubleArray(6)               // [x, y, z, vx, vy, vz]
    private val p = Array(6) { DoubleArray(6) }  // covariance, row-major

    // Innovation-bias gate (guide's sanctioned adaptive-Q upgrade): an EMA of
    // the raw innovation per axis. White innovations keep |ema| small; a real
    // maneuver (a turn, a start/stop) leaves a persistent bias which we detect
    // against the EMA's null variance beta/(2-beta) and answer by inflating
    // this step's Q so velocity can chase. Straight walking never trips it.
    private val innovEma = DoubleArray(3)
    private val emaBeta = 0.3
    private val biasGateSq = 1.5 * 1.5
    private val qInflateCap = 16.0
    private var q4 = 0.0
    private var q3 = 0.0
    private var q2 = 0.0

    override fun update(px: Double, py: Double, pz: Double, nowMs: Long) {
        // A fix with any non-finite coord is an absent measurement: ignore it.
        if (!px.isFinite() || !py.isFinite() || !pz.isFinite()) return

        if (!initialized || (nowMs - lastFixMs) > config.lostTimeoutMs) {
            // First fix (or re-arm after lost): position from the fix, velocity
            // reset to zero with a loose prior (sigma_v0 = 2.5 m/s). The first
            // update IS the measurement — no predict step.
            x[0] = px; x[1] = py; x[2] = pz
            x[3] = 0.0; x[4] = 0.0; x[5] = 0.0
            for (i in 0 until 6) p[i].fill(0.0)
            p[0][0] = 1e6; p[1][1] = 1e6; p[2][2] = 1e6
            p[3][3] = 6.25; p[4][4] = 6.25; p[5][5] = 6.25
            innovEma.fill(0.0)
            initialized = true
            lastFixMs = nowMs
            return
        }

        val dt = ((nowMs - lastFixMs) / 1000.0).coerceAtLeast(0.0)
        predictStep(dt)
        measurementUpdate(px, py, pz)
        lastFixMs = nowMs
    }

    override fun predict(horizonMs: Long): Target3D? {
        if (!initialized) return null
        // Mean-only extrapolation from the last fix out to clock() + horizon
        // (covariance untouched — coasting must never blow up or go null).
        val dtAhead = ((clock() - lastFixMs) / 1000.0).coerceAtLeast(0.0) + horizonMs / 1000.0
        return Target3D(
            x[0] + x[3] * dtAhead,
            x[1] + x[4] * dtAhead,
            x[2] + x[5] * dtAhead,
            horizonMs,
        )
    }

    override fun reset() {
        initialized = false
        lastFixMs = 0L
        x.fill(0.0)
        for (i in 0 until 6) p[i].fill(0.0)
    }

    override val lost: Boolean
        get() = !initialized || clock() - lastFixMs > config.lostTimeoutMs

    // ---------------------------------------------------------------- filter

    /** x = F·x; P = F·P·Fᵀ + Q with F = [[I, dt·I], [0, I]] (guide math box). */
    private fun predictStep(dt: Double) {
        x[0] += dt * x[3]
        x[1] += dt * x[4]
        x[2] += dt * x[5]

        val qa2 = config.sigmaAccelMps2 * config.sigmaAccelMps2
        q4 = 0.25 * qa2 * dt * dt * dt * dt // dt⁴/4 · σa²
        q3 = 0.5 * qa2 * dt * dt * dt       // dt³/2 · σa²
        q2 = qa2 * dt * dt                  // dt²  · σa²

        // Blockwise F·P·Fᵀ (P symmetric, blocks pp / pv / vv):
        //   pp' = pp + dt(pv + pvᵀ) + dt²·vv
        //   pv' = pv + dt·vv
        //   vv' = vv
        val pp = Array(3) { i -> DoubleArray(3) { j ->
            p[i][j] + dt * (p[i][j + 3] + p[i + 3][j]) + dt * dt * p[i + 3][j + 3]
        } }
        val pv = Array(3) { i -> DoubleArray(3) { j -> p[i][j + 3] + dt * p[i + 3][j + 3] } }
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                p[i][j] = pp[i][j] + if (i == j) q4 else 0.0
                p[i][j + 3] = pv[i][j] + if (i == j) q3 else 0.0
                p[i + 3][j] = pv[j][i] + if (i == j) q3 else 0.0
                p[i + 3][j + 3] = p[i + 3][j + 3] + if (i == j) q2 else 0.0
            }
        }
        symmetrize()
    }

    /** y = z − H·x; S = P_pp + R; K = P·Hᵀ·S⁻¹; x += K·y; P = (I − K·H)·P. */
    private fun measurementUpdate(zx: Double, zy: Double, zz: Double) {
        val r = config.sigmaFixM * config.sigmaFixM
        val s = Array(3) { i -> DoubleArray(3) { j -> p[i][j] + if (i == j) r else 0.0 } }
        val sInv = invert3(s) ?: return // singular S (shouldn't happen): skip fix

        val y0 = zx - x[0]
        val y1 = zy - x[1]
        val y2 = zz - x[2]

        // Innovation-bias maneuver gate: EMA of the innovation per axis; if
        // its squared magnitude persistently exceeds biasGateSq * (null EMA
        // variance), inflate this step's Q blocks by min(cap, bias^2) so the
        // velocity can chase a real turn instead of lagging it.
        innovEma[0] = (1.0 - emaBeta) * innovEma[0] + emaBeta * y0
        innovEma[1] = (1.0 - emaBeta) * innovEma[1] + emaBeta * y1
        innovEma[2] = (1.0 - emaBeta) * innovEma[2] + emaBeta * y2
        val varScale = emaBeta / (2.0 - emaBeta)
        val bias2 = (innovEma[0] * innovEma[0] / (varScale * s[0][0]) +
            innovEma[1] * innovEma[1] / (varScale * s[1][1]) +
            innovEma[2] * innovEma[2] / (varScale * s[2][2])) / 3.0
        if (bias2 > biasGateSq) {
            val extra = min(qInflateCap, bias2) - 1.0
            for (i in 0 until 3) {
                p[i][i] += extra * q4
                p[i][i + 3] += extra * q3
                p[i + 3][i] += extra * q3
                p[i + 3][i + 3] += extra * q2
            }
        }

        // K (6×3): K = P[:,0:3] · S⁻¹  (H = [I3 | 0], so Hᵀ picks the first block).
        val k = Array(6) { i -> DoubleArray(3) { c ->
            p[i][0] * sInv[0][c] + p[i][1] * sInv[1][c] + p[i][2] * sInv[2][c]
        } }
        for (i in 0 until 6) x[i] += k[i][0] * y0 + k[i][1] * y1 + k[i][2] * y2

        // P = (I − K·H)·P: K is 6×3, so ALL rows change (row_i −= Σ_c K[i,c]·P[c,:] for c<3).
        val pOld = Array(6) { p[it].copyOf() }
        for (i in 0 until 6) {
            for (j in 0 until 6) {
                p[i][j] = pOld[i][j] -
                    (k[i][0] * pOld[0][j] + k[i][1] * pOld[1][j] + k[i][2] * pOld[2][j])
            }
        }
        symmetrize()
    }

    private fun symmetrize() {
        for (i in 0 until 6) for (j in i + 1 until 6) {
            val m = 0.5 * (p[i][j] + p[j][i])
            p[i][j] = m
            p[j][i] = m
        }
    }

    /** 3×3 inverse via adjugate/determinant; null if (near-)singular. */
    private fun invert3(m: Array<DoubleArray>): Array<DoubleArray>? {
        val a = m[0][0]; val b = m[0][1]; val c = m[0][2]
        val d = m[1][0]; val e = m[1][1]; val f = m[1][2]
        val g = m[2][0]; val h = m[2][1]; val i = m[2][2]
        val det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
        if (!det.isFinite() || abs(det) < 1e-15) return null
        val inv = 1.0 / det
        return arrayOf(
            doubleArrayOf((e * i - f * h) * inv, (c * h - b * i) * inv, (b * f - c * e) * inv),
            doubleArrayOf((f * g - d * i) * inv, (a * i - c * g) * inv, (c * d - a * f) * inv),
            doubleArrayOf((d * h - e * g) * inv, (b * g - a * h) * inv, (a * e - b * d) * inv),
        )
    }
}
