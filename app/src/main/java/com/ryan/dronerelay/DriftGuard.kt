package com.ryan.dronerelay

import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.max

/**
 * Every knob of the drift-guard in one block, each with its provenance (Option D, card t_a23f7608, 2026-11-30).
 *
 * WHY THIS MODULE EXISTS — the K-16 bound, quoted:
 * K-16 closeout (K16_DOMAIN_RAND_REPORT.md, OPERATOR CLOSEOUT, Ryan 2026-11-30): The documented wind tolerance bound of the SHIPPED policy - ~0.3 m/s steady / ~1.0 m/s gust - is the uncompensated outer-loop policy bound: what the policy itself survives with NO flight-controller help. On the real Mavic Mini, Virtual Stick velocity mode closes its own inner steady-wind hold loop, which cancels quasi-steady drift before this bound applies. The residual-drift duty in the relay layer is this classical drift-guard, NOT re-learned by the policy. K-16 FC-RESIDUAL wind model: cancellation residual bias U[0.2,0.4] m/s + AR(1) gust, tau ~1.5 s, stationary sigma ~0.6 m/s, clip +-1.2 m/s.
 */
data class DriftGuardConfig(
    val DEADBAND_MPS: Float = 0.10f,           // residual deadband; below the 0.2 m/s minimum leaked FC residual so the guard never misses a real residual, above fused-velocity noise
    val KP: Float = 0.8f,                      // proportional gain (1/s) on |residual| - DEADBAND
    val MAX_CORRECTION_MPS: Float = 0.6f,      // cap = K-16 AR(1) gust stationary sigma (~0.6 m/s): exactly the duty that leaks through the FC
    val HOLD_DEADBAND_MPS: Float = 0.05f,      // hold-mode deadband: tighter than DEADBAND because a commanded zero leaves no legit motion to excuse
    val HOLD_KP: Float = 1.2f,                 // hold-mode gain: 1.2/s -> ~0.8 s settling on a drifted hover
    val STATIONARY_CMD_MPS: Float = 0.05f,     // hypot(fwd,right) at/below which the commanded horizontal velocity is a hold
    val STOP_V_LOOKAHEAD_M: Float = 1.0f,      // boundary lookahead floor for the stop_v override (braking-distance proxy; final cmd also checked at |v|*0.5 + this)
)

/**
 * Home-relative N/E world frame (the same frame the Pilot computes with Geo.northEast). Pure query: true = corridor free.
 * K-18 will wire the real OccMap/stop_v behind this; until then [NoBoundary] keeps the guard drift-only.
 */
interface BoundaryMap {
    fun freeAlong(originNorthM: Float, originEastM: Float, dirN: Float, dirE: Float, distM: Float): Boolean
}

/** Placeholder boundary (no OccMap on this branch yet): everything is free. */
object NoBoundary : BoundaryMap {
    override fun freeAlong(originNorthM: Float, originEastM: Float, dirN: Float, dirE: Float, distM: Float) = true
}

/** Guard verdict: the rewritten command + the world-frame correction it applied + stop_v flag + short human reasons. */
data class Result(val cmd: VelCmd, val corrN: Float, val corrE: Float, val stopV: Boolean, val reasons: List<String>)

/**
 * The classical residual drift-guard (Option D): stateless P-control on (measured ground velocity - commanded ground
 * velocity) in the world N/E frame, plus the stop_v boundary override. Deterministic pure Kotlin — no Android imports,
 * no learned components, runs on the JVM (the whole point: K-16 proved the camera-only policy provably cannot cancel
 * the FC-leaked residual, so the relay layer does it classically). See the K-16 quote on DriftGuardConfig.
 */
object DriftGuard {
    private val default = DriftGuardConfig()

    /**
     * The ONE entry point. cmd is BODY frame (FlightLink contract), telem carries world velN/velE + yaw.
     * NEVER touches cmd.down or cmd.yawRate (stop_v is a GROUND stop: attitude/altitude/yaw commands stay),
     * never reads the camera, holds no state.
     */
    fun correct(
        cmd: VelCmd, telem: Telemetry, northM: Float, eastM: Float,
        boundary: BoundaryMap = NoBoundary, cfg: DriftGuardConfig = default,
    ): Result {
        val yaw = telem.yaw.toFloat()
        val (cwN, cwE) = Geo.bodyToNe(cmd.fwd, cmd.right, yaw)          // commanded world N/E velocity
        val mN = telem.velN.toFloat(); val mE = telem.velE.toFloat()    // measured ground velocity
        val rN = mN - cwN; val rE = mE - cwE                             // residual = what the FC failed to deliver
        val cmdHz = hypot(cmd.fwd, cmd.right)
        val measHz = hypot(mN, mE)

        var corrN = 0f; var corrE = 0f
        val reasons = ArrayList<String>(2)
        var holdMode = false
        if (cmdHz <= cfg.STATIONARY_CMD_MPS) {
            // HOVER_PIVOT case: pivoting in place to track the walker must not slide -> hold ZERO GROUND VELOCITY,
            // gain on the raw measured velocity (no "residual" to speak of when the command is zero).
            holdMode = true
            if (measHz > cfg.HOLD_DEADBAND_MPS) { corrN = -cfg.HOLD_KP * mN; corrE = -cfg.HOLD_KP * mE }
        } else {
            val resHz = hypot(rN, rE)
            if (resHz > cfg.DEADBAND_MPS) {
                val k = cfg.KP * (resHz - cfg.DEADBAND_MPS) / resHz
                corrN = -k * rN; corrE = -k * rE
            }
        }
        val corrHz = hypot(corrN, corrE)
        if (corrHz > cfg.MAX_CORRECTION_MPS) {        // cap = the gust sigma the guard is contracted to absorb, no more
            val k = cfg.MAX_CORRECTION_MPS / corrHz
            corrN *= k; corrE *= k
        }
        if (corrHz > 1e-6f) {
            reasons += if (holdMode) "drift-guard hold (pivot)"
            else "drift-guard corr " + fmt(corrHz) + " m/s brg " + bearingDeg(corrN, corrE)
        }

        // stop_v OVERRIDES both the guard correction AND the policy proposal (priority: safety > stop_v > guard > policy).
        // Either the MEASURED drift or the FINAL corrected velocity heading into a blocked cell triggers a ground stop.
        // Under stop_v the horizontal goes to zero but cmd.down and cmd.yawRate are KEPT: stop_v = ground-stop, the
        // aircraft still holds its yaw/altitude attitude commands (a full VelCmd.ZERO would drop yaw control mid-pivot).
        var stopV = false
        if (measHz > cfg.DEADBAND_MPS && boundaryBlocked(boundary, northM, eastM, mN, mE, measHz, cfg)) stopV = true
        val finN = cwN + corrN; val finE = cwE + corrE
        val finHz = hypot(finN, finE)
        if (!stopV && finHz > 0.01f && boundaryBlocked(boundary, northM, eastM, finN, finE, finHz, cfg)) stopV = true
        if (stopV) reasons += "stop-v: drift toward boundary"

        var outN = finN; var outE = finE
        if (stopV) { outN = 0f; outE = 0f }
        val hz = hypot(outN, outE)                     // silent 1.0 m/s safety envelope; SafetyLayer keeps FINAL authority
        if (hz > 1.0f) { val k = 1.0f / hz; outN *= k; outE *= k }
        val (fF, fR, _) = Geo.nedToBody(outN, outE, cmd.down, yaw)
        return Result(VelCmd(fF, fR, cmd.down, cmd.yawRate), corrN, corrE, stopV, reasons)
    }

    private fun boundaryBlocked(b: BoundaryMap, n: Float, e: Float, vN: Float, vE: Float, vHz: Float, cfg: DriftGuardConfig): Boolean {
        val look = max(cfg.STOP_V_LOOKAHEAD_M, vHz * 0.5f)   // braking-distance proxy: faster -> look farther
        return !b.freeAlong(n, e, vN / vHz, vE / vHz, look)
    }

    private fun fmt(v: Float): String = String.format(java.util.Locale.US, "%.2f", v)  // locale-pinned: JVM tests and the phone must agree
    private fun bearingDeg(n: Float, e: Float): Int {
        var d = Math.toDegrees(atan2(e.toDouble(), n.toDouble())).toFloat()
        if (d < 0f) d += 360f
        return d.toInt()
    }
}
