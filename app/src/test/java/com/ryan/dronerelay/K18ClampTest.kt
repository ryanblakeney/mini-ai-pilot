package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** A stub policy that always returns one fixed action (adversarial cases included). */
private class StubPolicy(private val act: FloatArray) : ActionPolicy {
    override val available = true
    override fun infer(x93: FloatArray) = act.copyOf()
}

/**
 * K-18: the decode chain can NEVER emit forward < 0 — ONNX guarantees it in-graph, the card demands a
 * hard clamp outside too ([StopShield.hardForwardOnly]), and the shield may only scale DOWN. Adversarial
 * input: a policy returning negative vx (which the shipped model cannot, but the chain must survive it).
 */
class K18ClampTest {

    @Test
    fun adversarialNegativeVxClampsToZero() {
        val act = floatArrayOf(-1.7f, 0.9f, 0.3f)
        val cmd = FollowV2Policy.decode(act, down = -0.2f, yawRateRadS = act[2])
        assertEquals(0f, cmd.fwd, 0f)                       // hard clamp: exactly 0, never negative
        assertEquals(0.9f, cmd.right, 1e-6f)
        assertEquals(-0.2f, cmd.down, 1e-6f)
        // through the shield (no obstacles): unchanged, still >= 0
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(50f, 50f, 1f, 0L)))      // far away, does not shield
        val s = StopShield.scale(cmd, occ, 0f, 0f, 0.0, true)
        assertTrue("shielded cmd fwd must stay >= 0, got ${s.cmd.fwd}", s.cmd.fwd >= 0f)
        assertEquals(0f, FollowV2Behavior.reclamp(s.cmd).fwd, 0f)
    }

    @Test
    fun fullChainNeverNegative() {
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(3f, 0f, 1.5f, 1000L)))   // obstacle 3 m north
        val policies = listOf(
            floatArrayOf(-1f, -1f, -1f), floatArrayOf(-0.001f, 0f, 0f), floatArrayOf(1.6f, 1.6f, 0.8f),
            floatArrayOf(0f, -1.6f, 0f),
        )
        val headings = floatArrayOf(0f, 45f, 179f, -90f, 270f)
        for (act in policies) for (hd in headings) {
            val stub: ActionPolicy = StubPolicy(act)
            val decoded = FollowV2Policy.decode(stub.infer(FloatArray(93)), 0f, act[2])
            val scaled = StopShield.scale(decoded, occ, 0f, 0f, Math.toRadians(hd.toDouble()), true)
            val out = FollowV2Behavior.reclamp(FollowV2Policy.sanitize(scaled.cmd))
            assertTrue("fwd=${out.fwd} act=${act.toList()} hd=$hd", out.fwd >= 0f)
            assertTrue("finite: $out", out.fwd.isFinite() && out.right.isFinite() && out.down.isFinite() && out.yawRate.isFinite())
        }
    }

    @Test
    fun hardForwardOnlyHelper() {
        assertEquals(0f, StopShield.hardForwardOnly(-3f), 0f)
        assertEquals(0f, StopShield.hardForwardOnly(-0.0001f), 0f)
        assertEquals(1.2f, StopShield.hardForwardOnly(1.2f), 0f)
        assertEquals(0f, StopShield.hardForwardOnly(0f), 0f)
    }

    @Test
    fun safetyLayerClampPrevForwardPreventsFollowToPolicyBleed() {
        val safety = SafetyLayer()
        val inp1 = SafetyInput(1000L, 1000L, 1000L, 2.0f, 0f, 0f, 0f, 80, null, true)
        // Simulate legacy Mode.FOLLOW backing up at -0.2 m/s
        val r1 = safety.filter(VelCmd(-0.2f, 0f, 0f, 0f), inp1)
        assertTrue("FOLLOW should be allowed to slew negative", r1.cmd.fwd < 0f)
        // On Mode.POLICY entry, Pilot calls clampPrevForwardNonNegative()
        safety.clampPrevForwardNonNegative()
        val inp2 = SafetyInput(1050L, 1050L, 1050L, 2.0f, 0f, 0f, 0f, 80, null, true)
        val r2 = safety.filter(VelCmd(0.01f, 0f, 0f, 0f), inp2)
        assertTrue("first POLICY tick must never bleed negative fwd, got ${r2.cmd.fwd}", r2.cmd.fwd >= 0f)
    }
}
