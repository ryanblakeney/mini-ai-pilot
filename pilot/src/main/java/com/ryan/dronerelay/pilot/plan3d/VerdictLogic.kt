package com.ryan.dronerelay.pilot.plan3d

import com.ryan.dronerelay.pilot.plan.Behavior
import kotlin.math.hypot

/**
 * Per-seed verdict state machine (PLAN3D_EVAL_DECISIONS §5), pure and socket-free: the runner
 * feeds one tick per loop iteration and acts on the first non-null hit.
 *
 * First-fires order (doc order): arrived, crashed (box contact), stuck-12s, stuck-no-progress,
 * timeout (counts as stuck), fence/lost.
 */
enum class EvalVerdict { ARRIVED, CRASHED, STUCK, LOST }

/** A fired verdict with an honest machine-readable reason tag. */
data class VerdictHit(val verdict: EvalVerdict, val reason: String)

data class VerdictConfig(
    val stuckS: Long = 12_000L,               // Behavior.STUCK continuously this long
    val progressWindowMs: Long = 25_000L,     // trailing window for the progress rule
    val progressMinM: Float = 0.5f,           // net goal-distance reduction required
    val progressMinFlightMs: Long = 20_000L,  // rule dormant until flight is this old
    val fenceRadiusM: Float = 30f,            // > this from P0 -> lost
    val altMinM: Float = 0.5f,                // alt band (AGL) -> lost outside
    val altMaxM: Float = 9f,
    val timeoutMs: Long = 180_000L,           // counts as stuck, reason=timeout
)

/**
 * Feed [tick] with the true pose + latest planner behaviour + box clearance, all stamped with the
 * LOCAL clock. Call [start] once at settle time (P0 fixed there).
 */
class VerdictMonitor(val cfg: VerdictConfig = VerdictConfig()) {
    private var startMs = -1L
    private var p0N = 0f; private var p0E = 0f
    private var firstStuckMs = -1L
    private var goalN = 0f; private var goalE = 0f

    /** (tMs, distance-to-goal) history for the trailing-window rule, pruned to ~window+slack. */
    private val distHist = ArrayDeque<Pair<Long, Float>>()

    fun start(nowMs: Long, p0North: Float, p0East: Float, goalNorth: Float, goalEast: Float) {
        startMs = nowMs; p0N = p0North; p0E = p0East; goalN = goalNorth; goalE = goalEast
        firstStuckMs = -1L
        distHist.clear()
    }

    /**
     * One eval tick. behavior may be null before the first plan; clearance is the signed
     * minBoxClearance with the crash margin applied (<= 0 means contact), +Inf while no boxes.
     */
    fun tick(nowMs: Long, behavior: Behavior?, altM: Float, north: Float, east: Float, minBoxClearanceM: Float): VerdictHit? {
        if (startMs < 0L) return null
        if (behavior == Behavior.ARRIVE) return VerdictHit(EvalVerdict.ARRIVED, "arrive")
        if (minBoxClearanceM.isFinite() && minBoxClearanceM <= 0f) return VerdictHit(EvalVerdict.CRASHED, "box_contact")

        if (behavior == Behavior.STUCK) {
            if (firstStuckMs < 0L) firstStuckMs = nowMs
            if (nowMs - firstStuckMs >= cfg.stuckS) return VerdictHit(EvalVerdict.STUCK, "stuck_12s")
        } else firstStuckMs = -1L

        val dGoal = horizDist(north, east, goalN, goalE)
        distHist.addLast(nowMs to dGoal)
        while (distHist.isNotEmpty() && distHist.first().first < nowMs - cfg.progressWindowMs - 2_000L) distHist.removeFirst()
        if (nowMs - startMs > cfg.progressMinFlightMs) {
            val ref = distHist.lastOrNull { it.first <= nowMs - cfg.progressWindowMs }
            if (ref != null && ref.second - dGoal < cfg.progressMinM) return VerdictHit(EvalVerdict.STUCK, "no_progress")
        }

        if (nowMs - startMs >= cfg.timeoutMs) return VerdictHit(EvalVerdict.STUCK, "timeout")

        if (horizDist(north, east, p0N, p0E) > cfg.fenceRadiusM) return VerdictHit(EvalVerdict.LOST, "fence_range")
        if (altM < cfg.altMinM || altM > cfg.altMaxM) return VerdictHit(EvalVerdict.LOST, "fence_alt")
        return null
    }

    companion object {
        /** |v| settle helper shared with the runner (world NED velocity components). */
        fun speed(vn: Float, ve: Float, vd: Float): Float =
            hypot(hypot(vn.toDouble(), ve.toDouble()), vd.toDouble()).toFloat()
    }
}
