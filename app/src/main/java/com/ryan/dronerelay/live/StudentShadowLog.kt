package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.core.VelCmd
import kotlin.math.abs

/**
 * IMIT-2b shadow agreement log. One "su" JSON line per GATED cycle (gated = every plan cycle the
 * gate saw, accepted or vetoed) + an "sx" summary every [summaryEvery] gated cycles. Records only:
 * it never touches a command channel.
 *
 * Agreement ignores the planner's right/down channels on purpose: the twin action is only
 * (forward, yaw) — the student cannot command lateral/vertical at all — so agreement is defined
 * only on the two channels both pilots can express: |Δfwd| <= 0.4 m/s && |Δyaw dps| <= 12.
 */
class StudentShadowLog(val summaryEvery: Int = 20) {
    var gated = 0; private set
    var agreed = 0; private set
    private var sinceSummary = 0

    fun agree(student: VelCmd, planner: VelCmd): Boolean =
        abs(student.fwd - planner.fwd) <= 0.4f && abs(student.yawRate - planner.yawRate) <= 12f

    /** su line (+ sx line when the summary counter rolls). ms = the student infer time in ms. */
    fun record(tMs: Long, a0: Float, a1: Float, student: VelCmd, gate: GateResult, planner: VelCmd, inferMs: Double): List<String> {
        gated++; sinceSummary++
        val ag = agree(student, planner)
        if (ag) agreed++
        val out = ArrayList<String>(2)
        out += """{"k":"su","t":$tMs,"a0":${f(a0)},"a1":${f(a1)},"fwd":${f(student.fwd)},"yaw":${f(student.yawRate)},""" +
            """"ok":${gate.accepted},"why":"${gate.reason}","pl_fwd":${f(planner.fwd)},"pl_yaw":${f(planner.yawRate)},"agree":$ag,"ms":${String.format(java.util.Locale.US, "%.1f", inferMs)}}"""
        if (sinceSummary >= summaryEvery) {
            sinceSummary = 0
            out += """{"k":"sx","n":$gated,"agree":$agreed,"pct":${if (gated > 0) agreed * 100 / gated else 0}}"""
        }
        return out
    }

    /** Logged once when the flag is on but no compiled student model is available; the caller then disables quietly. */
    fun unavailable(tMs: Long): String = """{"k":"su","t":$tMs,"why":"model-unavailable"}"""

    private fun f(x: Float) = String.format(java.util.Locale.US, "%.2f", x)
}
