package com.ryan.dronerelay

/**
 * FIELD TEST pure test logic: the T2 leg-timing model, the braking-calibration fit, and the T3 pass criteria.
 * Pure Kotlin (no Android), so the calibration math is unit-tested on synthetic velocity curves (FieldTestLogicTest).
 */
object FieldTestLogic {

    // ---------------------------------------------------------------- T2 survey + braking sequence model

    data class T2Leg(val name: String, val plannedS: Double)

    /** (a) hold 2 s, (b) 360° yaw survey at 0.5 rad/s for 11 s, (c) hold 2 s, (d) forward 0.8 m/s for 2.5 s, (e) stop + hold 3 s. */
    val T2_LEGS: List<T2Leg> = listOf(
        T2Leg("HOLD1", 2.0),
        T2Leg("SURVEY", 11.0),
        T2Leg("HOLD2", 2.0),
        T2Leg("FWD", 2.5),
        T2Leg("STOPOUT", 3.0),
    )
    const val T2_BUDGET_S = 30.0
    const val SURVEY_YAW_RATE_DEG_S = 28.6479f      // 0.5 rad/s clockwise
    const val T2_FWD_MPS = 0.8f                     // == the FieldGuard hard cap; the guard clamps it anyway
    /** PASS rule: every leg within ±20% of its planned time budget AND stop (<0.1 m/s) reached within 4 s. */
    const val T2_LEG_TOL = 0.20
    const val T2_STOP_REACH_S = 4.0
    const val T2_STOP_SPEED_MPS = 0.1

    /** Per-leg PASS flags: measured duration within ±20% of plan (a leg missing from the map FAILs). */
    fun t2LegsOk(measuredS: Map<String, Double>): List<Pair<T2Leg, Boolean>> =
        T2_LEGS.map { leg ->
            val m = measuredS[leg.name]
            leg to (m != null && kotlin.math.abs(m - leg.plannedS) <= leg.plannedS * T2_LEG_TOL)
        }

    fun t2Pass(legsOk: List<Pair<T2Leg, Boolean>>, stopReachedS: Double?): Boolean =
        legsOk.all { it.second } && stopReachedS != null && stopReachedS.isFinite() && stopReachedS <= T2_STOP_REACH_S

    /**
     * Braking calibration fit. Stop model:  stopDistance(v0) = REACT*v0 + v0²/(2·decel).
     * Inputs: samples of (tMs since the STOP command was sent, ground speed m/s) and v0 = speed at the command.
     *  - reaction time: delay before the speed first drops below 95% of v0 (the stick/RJ latency the model folds in);
     *  - t90: time to fall below 10% of v0 (stop-reached measure; > 4 s -> the T2 PASS rule fails it separately);
     *  - stopping distance: trapezoidal integral of speed from the command to t90;
     *  - decel: the second term solved for: decel = v0² / (2·max(d − REACT·v0, ε)) — the model inverted;
     *  - peakDecel: max |dv/dt| over the sampled curve.
     * Returns null when there is no usable decay (never dropped below 90% of v0 -> nothing was fitted).
     */
    data class BrakeFit(val reactionS: Double, val decelMps2: Double, val stopDistM: Double,
                        val t90S: Double, val peakDecelMps2: Double, val v0Mps: Double)

    fun fitBrake(samples: List<Pair<Long, Float>>, v0: Float): BrakeFit? {
        if (samples.size < 3 || v0 <= 0.01f) return null
        val s = samples.sortedBy { it.first }
        val t0 = s.first().first.toDouble()
        // t90: first sample with speed <= 10% of v0
        val t90e = s.firstOrNull { it.second <= 0.1f * v0 } ?: return null
        val t90 = (t90e.first - t0) / 1000.0
        // reaction: first sample with speed < 95% of v0 (before that the aircraft still flies the old setpoint)
        val react = s.firstOrNull { it.second < 0.95f * v0 }?.let { (it.first - t0) / 1000.0 } ?: 0.0
        // stopping distance = trapezoid of speed over [t0, t90] (samples before the command may carry t < 0; clamp)
        var dist = 0.0
        for (i in 1 until s.size) {
            val ta = ((s[i - 1].first - t0).coerceAtLeast(0.0)) / 1000.0
            val tb = ((s[i].first - t0).coerceAtLeast(0.0)) / 1000.0
            if (tb <= 0 || ta >= t90) continue
            val tStop = minOf(tb, t90)
            dist += ((s[i - 1].second + s[i].second) / 2.0) * (tStop - ta)
        }
        var peak = 0.0
        for (i in 1 until s.size) {
            val dt = (s[i].first - s[i - 1].first) / 1000.0
            if (dt <= 0) continue
            val a = kotlin.math.abs(s[i].second - s[i - 1].second) / dt
            if (a > peak) peak = a
        }
        val cruise = maxOf(v0.toDouble(), 0.01)
        val brakeDist = maxOf(dist - react * cruise, 1e-6)
        val decel = cruise * cruise / (2.0 * brakeDist)
        if (!decel.isFinite() || decel <= 0 || !t90.isFinite()) return null
        return BrakeFit(reactionS = react, decelMps2 = decel, stopDistM = dist, t90S = t90, peakDecelMps2 = peak, v0Mps = cruise)
    }

    // ---------------------------------------------------------------- T3 shadow-mode person approach criteria

    const val T3_LOCK_MIN = 0.90          // detector lock >= 90% of ticks
    const val T3_DEPTH_MIN = 0.80         // depth-valid-at-person >= 80% of ticks
    const val T3_DSTOP_MIN_M = 1.5        // would-have-stopped distance window (WARN outside, spec: PASS inside)
    const val T3_DSTOP_MAX_M = 4.5

    enum class T3Result { PASS, WARN, FAIL }
    data class T3Verdict(val result: T3Result, val lockFrac: Double, val depthFrac: Double,
                         val dStopM: Double?, val reasons: List<String>)

    /**
     * T3 PASS gate (exact spec): detector lock >= 90%, depth-valid-at-person >= 80%, and the first
     * would_have_stopped distance d_stop within 1.5..4.5 m. Lock/depth failures FAIL; a d_stop outside the
     * window is a WARN reported with the number (per spec); no stop event at all is also a WARN with the number n/a.
     * TODO(ryan-spec): the spec tail beyond 'd_person, clear_fwd, commanded' was truncated in Ryan's message —
     * extra per-tick criteria (e.g. on clear_fwd_m or commanded_vx sanity) plug in here as additional `reasons`.
     */
    fun t3Evaluate(ticks: Int, lockTicks: Int, depthValidTicks: Int, dStopM: Double?): T3Verdict {
        if (ticks <= 0) return T3Verdict(T3Result.FAIL, 0.0, 0.0, dStopM, listOf("no ticks"))
        val lock = lockTicks.toDouble() / ticks
        val depth = depthValidTicks.toDouble() / ticks
        val reasons = mutableListOf<String>()
        var result = T3Result.PASS
        if (lock < T3_LOCK_MIN) { result = T3Result.FAIL; reasons += "detector lock %.0f%% < 90%%".format(lock * 100) }
        if (depth < T3_DEPTH_MIN) { result = T3Result.FAIL; reasons += "depth-valid-at-person %.0f%% < 80%%".format(depth * 100) }
        if (dStopM == null) { if (result == T3Result.PASS) result = T3Result.WARN; reasons += "would_have_stopped never fired (d_stop n/a)" }
        else if (dStopM < T3_DSTOP_MIN_M || dStopM > T3_DSTOP_MAX_M) {
            if (result == T3Result.PASS) result = T3Result.WARN
            reasons += "d_stop %.1f m outside %.1f..%.1f m".format(dStopM, T3_DSTOP_MIN_M, T3_DSTOP_MAX_M)
        }
        return T3Verdict(result, lock, depth, dStopM, reasons)
    }
}
