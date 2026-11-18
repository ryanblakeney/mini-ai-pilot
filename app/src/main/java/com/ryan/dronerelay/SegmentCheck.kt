package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.hypot

/**
 * 0.15.0-scale: the on-screen capture-checklist brain (pure, injectable timestamps via Telemetry.tMs — no clock of its own).
 *
 * A capture segment is GOOD once >= [minDistM] of straight-line distance has been accumulated in ONE unbroken
 * straight run while the ground speed stayed inside [minSpeed]..[maxSpeed] m/s. "Straight" = every sample's heading
 * (yaw) stays within +/- [yawTolDeg] of the run's running mean; a break resets the RUN accumulation ([breaks] counts
 * them). [distanceM] (the displayed DISTANCE) keeps counting from segment start regardless.
 * Big dt jumps (> [maxDtSec] s: link gaps, clock jumps) are NEVER integrated and end the current run — fail honest.
 * [newSegment] resets distance / speed / straight-run counters and re-arms GOOD; the clock stays simple (lastTMs only).
 */
class SegmentCheck(
    private val minDistM: Double = 15.0,
    private val minSpeed: Double = 1.0,
    private val maxSpeed: Double = 4.0,
    private val yawTolDeg: Double = 10.0,
    private val maxDtSec: Double = 1.0,
    /** 0.15.4: after a GOOD pass, the next pass starts by itself as soon as the drone slows below [minSpeed] (no button). */
    private val autoAdvance: Boolean = false,
) {
    var passCount: Int = 0; private set            // GOOD passes so far (auto-advance mode)
    var segmentName: String = "Segment 1"          // editable from the UI (event text uses it)
    var distanceM: Double = 0.0; private set       // since segment start (the displayed DISTANCE)
    var straightM: Double = 0.0; private set       // the current unbroken straight run
    var speedMs: Double = Double.NaN; private set  // current ground speed
    var tiltDeg: Double = Double.NaN; private set  // = gimbal pitch (the displayed TILT)
    var good: Boolean = false; private set         // once met; New segment re-arms
    var breaks: Int = 0; private set               // straight runs reset by wobble/speed — for honest logs

    private var lastTMs: Long? = null
    private var runOpen = false
    private var baseYaw = 0.0                      // first yaw of the run (unwrapping reference)
    private var yawSumRel = 0.0                    // sum of (yaw - baseYaw) over the run
    private var runN = 0
    private var runDurSec = 0.0

    /** Feed one telemetry sample (any thread). Returns the "segment-good" event info EXACTLY once, when the segment first becomes good. */
    @Synchronized
    fun feed(t: Telemetry): String? {
        val prev = lastTMs
        lastTMs = t.tMs
        speedMs = hypot(t.velN, t.velE)
        tiltDeg = t.gimbalPitch
        val p = prev ?: return null
        val dt = (t.tMs - p) / 1000.0
        if (dt <= 0.0) return null                            // out-of-order stamp: ignored
        if (dt > maxDtSec) { resetRun(); return null }        // jump: never integrated, run broken
        val d = speedMs * dt
        distanceM += d
        if (good) {
            if (autoAdvance && speedMs < minSpeed) autoNext()   // 0.15.4: slowed down after a good pass -> next pass armed
            return null                                       // once good stays good until New segment (or auto-advance)
        }
        if (speedMs !in minSpeed..maxSpeed) { resetRun(); return null }
        if (!runOpen) {
            runOpen = true; baseYaw = t.yaw; yawSumRel = 0.0; runN = 0; straightM = 0.0; runDurSec = 0.0
        } else {
            val mean = baseYaw + yawSumRel / runN
            if (abs(yawDiff(t.yaw, mean)) > yawTolDeg) { breaks++; resetRun(); return null }
        }
        yawSumRel += yawDiff(t.yaw, baseYaw); runN++
        straightM += d; runDurSec += dt
        if (straightM >= minDistM) {
            good = true; passCount++
            val avg = if (runDurSec > 0) straightM / runDurSec else speedMs
            return "$segmentName dist=${"%.1f".format(straightM)} avg_speed=${"%.1f".format(avg)}"
        }
        return null
    }

    /** "New segment": reset distance / speed / straight-run counters and re-arm GOOD; the name stays for editing. */
    @Synchronized
    fun newSegment() {
        // 0.15.5: the button also moves to the next number (Ryan: "I push new segment but it keeps saying segment 1")
        if (distanceM > 0.5 || good) segmentName = nextName(segmentName)
        resetRun(); distanceM = 0.0; speedMs = Double.NaN; good = false; lastTMs = null
    }
    private fun nextName(n: String): String { val m = Regex("^(.*?)(\\d+)$").find(n); return if (m != null) m.groupValues[1] + (m.groupValues[2].toInt() + 1) else "$n 2" }

    private fun autoNext() {
        segmentName = nextName(segmentName)
        resetRun(); distanceM = 0.0; good = false
    }

    private fun resetRun() { runOpen = false; straightM = 0.0; yawSumRel = 0.0; runN = 0; runDurSec = 0.0 }

    /** Shortest signed yaw difference a-b, degrees in (-180, 180] (handles the +-180 wrap). */
    private fun yawDiff(a: Double, b: Double): Double {
        var d = (a - b) % 360.0
        if (d > 180.0) d -= 360.0
        if (d < -180.0) d += 360.0
        return d
    }
}
