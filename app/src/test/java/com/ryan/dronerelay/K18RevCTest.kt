package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * K18-REV-C regression tests: the infer-failure sentinel reaching the perf log, the never-acquired
 * target timing out on the same 20 s give-up window, and remapMetric's conservative all-far answer
 * for a degenerate EMA span. Plain JVM — no Robolectric, no ONNX.
 */
class K18RevCTest {

    @Test
    fun inferenceFailureSentinelReachesPerfLog() {
        val logs = ArrayList<String>()
        val boom = object : ActionPolicy {
            override val available = true
            override fun infer(x93: FloatArray): FloatArray = throw IllegalStateException("boom")
        }
        val beh = FollowV2Behavior(OccMap(), FollowSupervisorV2(), boom, { RecordingLink() }, { logs.add(it) })
        beh.onEngage(0L)
        // First policy tick (POLICY_PERIOD_MS=250, logTick starts 0): the perf line prints THIS tick.
        beh.step(Observation(tele(), 1000L, null, null, 0f, 0f, 0f))
        assertEquals(-1L, beh.lastInferMs)
        assertTrue("perf log must carry the -1 sentinel: $logs", logs.any { it.contains("infer -1 ms") })

        // A healthy policy on a fresh behaviour leaves a non-negative timing on the following tick.
        val ok = object : ActionPolicy {
            override val available = true
            override fun infer(x93: FloatArray) = floatArrayOf(0.8f, 0f, 0.2f)
        }
        val healthy = FollowV2Behavior(OccMap(), FollowSupervisorV2(), ok, { RecordingLink() }, {})
        healthy.onEngage(0L)
        healthy.step(Observation(tele(), 1000L, null, null, 0f, 0f, 0f))
        healthy.step(Observation(tele(), 1300L, null, null, 0f, 0f, 0f))
        assertTrue("healthy infer must time >= 0 ms, got ${healthy.lastInferMs}", healthy.lastInferMs >= 0L)
    }

    @Test
    fun neverAcquiredTargetTimesOut() {
        val constant = object : ActionPolicy {
            override val available = true
            override fun infer(x93: FloatArray) = floatArrayOf(0.8f, 0f, 0.2f)
        }
        val beh = FollowV2Behavior(OccMap(), FollowSupervisorV2(), constant, { RecordingLink() }, {})
        beh.onEngage(0L)
        // Still inside the 20 s window at tss = 1 s and 19 s: keeps flying on the never-seen feature.
        beh.step(Observation(tele(), 1000L, null, null, 0f, 0f, 0f))
        beh.step(Observation(tele(), 19000L, null, null, 0f, 0f, 0f))
        assertFalse("tss 19 s must not give up yet", beh.finished)
        assertTrue("must still be commanding forward flight", beh.lastCmd.fwd > 0f)
        // Past 20 s with zero sightings: the guard fires BEFORE the policy tick and returns ZERO.
        val cmd = beh.step(Observation(tele(), 21000L, null, null, 0f, 0f, 0f))
        assertTrue("never-acquired target must finish on the 20 s window", beh.finished)
        assertEquals(VelCmd.ZERO, cmd)
    }

    @Test
    fun remapMetricDegenerateSpanIsConservativeAllFar() {
        val rel = floatArrayOf(0f, 0.5f, 1f)
        for (lohi in listOf(Pair(0.5f, 0.5f), Pair(0.9f, 0.1f), Pair(Float.NaN, 0.5f), Pair(0.5f, Float.NaN))) {
            val out = DepthCloudMath.remapMetric(rel, lohi.first, lohi.second)
            assertEquals(rel.size, out.size)
            assertTrue("degenerate span $lohi must map everything to farM, got ${out.toList()}",
                out.all { it == DepthCloudMath.FAR_M })
        }
        // Non-degenerate path unchanged: rel 0 (min disparity) -> farM, rel 1 (max) -> nearM
        // (Float arithmetic: 6.0f - 1f*(6.0f-0.3f) = 0.3000002f, so compare with a small delta).
        val ok = DepthCloudMath.remapMetric(floatArrayOf(0f, 1f), 0f, 1f)
        assertEquals(DepthCloudMath.FAR_M, ok[0], 1e-4f)
        assertEquals(DepthCloudMath.NEAR_M, ok[1], 1e-4f)
    }
}

private fun tele() = Telemetry(
    System.currentTimeMillis(), "test", 0.0, 0.0, 0.0,
    41.0, -93.0, 2.1, 0.0, 0.0, 0.0, 80, 0.0, true, 14,
)
