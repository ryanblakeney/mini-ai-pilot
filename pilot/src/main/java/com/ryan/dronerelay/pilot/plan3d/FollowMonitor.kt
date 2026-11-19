package com.ryan.dronerelay.pilot.plan3d

import kotlin.math.hypot

/**
 * FOL-1 follow verdict machine (design contract E), the VerdictMonitor sibling: pure tick-in /
 * verdict-out, injected clock, socket-free. Mirrors the VerdictMonitorTest style (FollowMonitorTest).
 *
 * First-fires order (doc order): crashed (contact), ok (target done AND drone at the path end),
 * stuck (no progress over a trailing window), timeout (= stuck), fence/lost.
 *
 * PROGRESS SEMANTICS (differs from VerdictMonitor on purpose): in follow mode the goal MOVES, so
 * "goal distance reduced over the window" is meaningless — a perfectly following drone holds an
 * almost CONSTANT standoff distance while covering ground. Progress is therefore the drone's own
 * PATH LENGTH travelled inside the trailing window (cumulative odometry): 40 s of no_progress
 * means the drone stood still (planner freeze / target left it behind with no recovery), matching
 * the VerdictMonitor "no progress 40 s" intent on a moving target.
 */
enum class FollowVerdict { OK, CRASHED, STUCK, LOST }

data class FollowVerdictHit(val verdict: FollowVerdict, val reason: String)

class FollowMonitor(
    val timeoutMs: Long = 180_000L,            // counts as stuck, reason=timeout
    val progressWindowMs: Long = 40_000L,      // trailing window for the progress rule
    val progressMinM: Float = 0.5f,            // min path length travelled inside the window
    val endRadiusM: Float = 15f,               // ok requires drone within this of the path END
    val fenceRadiusM: Float = 30f,             // > this from P0 -> lost
    val altMinM: Float = 0.5f,
    val altMaxM: Float = 9f,
) {
    private var startMs = -1L
    private var p0N = 0f; private var p0E = 0f
    private var endN = 0f; private var endE = 0f
    private var cumM = 0f
    private var prevN = Float.NaN; private var prevE = Float.NaN

    /** (tMs, cumulative path length so far) — pruned to window + slack, VerdictMonitor style. */
    private val hist = ArrayDeque<Pair<Long, Float>>()

    fun start(nowMs: Long, p0North: Float, p0East: Float, endNorth: Float, endEast: Float) {
        startMs = nowMs; p0N = p0North; p0E = p0East; endN = endNorth; endE = endEast
        cumM = 0f; prevN = Float.NaN; prevE = Float.NaN
        hist.clear()
    }

    /**
     * One eval tick. contactM = signed twin-contact clearance (<= 0 means contact, +inf if no
     * boxes); targetDone = the latest G frame reported the walk finished.
     */
    fun tick(nowMs: Long, altM: Float, north: Float, east: Float, contactM: Float, targetDone: Boolean): FollowVerdictHit? {
        if (startMs < 0L) return null
        if (contactM.isFinite() && contactM <= 0f) return FollowVerdictHit(FollowVerdict.CRASHED, "box_contact")
        val dEnd = hypot((north - endN).toDouble(), (east - endE).toDouble()).toFloat()
        if (targetDone && dEnd <= endRadiusM) return FollowVerdictHit(FollowVerdict.OK, "target_done_at_end")
        if (!prevN.isNaN()) cumM += hypot((north - prevN).toDouble(), (east - prevE).toDouble()).toFloat()
        prevN = north; prevE = east
        hist.addLast(nowMs to cumM)
        while (hist.isNotEmpty() && hist.first().first < nowMs - progressWindowMs - 2_000L) hist.removeFirst()
        val ref = hist.firstOrNull { it.first <= nowMs - progressWindowMs }
        if (ref != null && cumM - ref.second < progressMinM) return FollowVerdictHit(FollowVerdict.STUCK, "no_progress")
        if (nowMs - startMs >= timeoutMs) return FollowVerdictHit(FollowVerdict.STUCK, "timeout")
        if (hypot((north - p0N).toDouble(), (east - p0E).toDouble()).toFloat() > fenceRadiusM)
            return FollowVerdictHit(FollowVerdict.LOST, "fence_range")
        if (altM < altMinM || altM > altMaxM) return FollowVerdictHit(FollowVerdict.LOST, "fence_alt")
        return null
    }
}
