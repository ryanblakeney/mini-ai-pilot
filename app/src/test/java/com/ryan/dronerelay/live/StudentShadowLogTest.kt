package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.core.VelCmd
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

/** Agreement math (tolerance edges, lateral-only planner cmd), "su"/"sx" JSON parseable, model-unavailable path. */
class StudentShadowLogTest {
    private fun gate(accepted: Boolean = true) =
        GateResult(accepted, if (accepted) "ok" else "stop-active", VelCmd(0.5f, 0f, 0f, 0f))

    @Test fun agreementToleranceEdges_inclusive() {
        val log = StudentShadowLog()
        assertTrue(log.agree(VelCmd(1.0f, 0f, 0f, 10f), VelCmd(1.4f, 0f, 0f, -2f)))       // fwd diff exactly 0.4, yaw diff exactly 12 -> agree
        assertFalse(log.agree(VelCmd(1.0f, 0f, 0f, 10f), VelCmd(1.41f, 0f, 0f, -2f)))
        assertFalse(log.agree(VelCmd(1.0f, 0f, 0f, 10f), VelCmd(1.0f, 0f, 0f, 22.1f)))
    }

    @Test fun plannerLateralOnlyChannels_doNotBreakAgreement() {
        val log = StudentShadowLog()
        // planner dodging sideways at full speed while fwd/yaw match the student: the twin student has no lateral/vertical channel -> agree
        assertTrue(log.agree(VelCmd(0.5f, 0f, 0f, 0f), VelCmd(0.5f, 3f, -2f, 5f)))
    }

    @Test fun suLineIsValidJson_andSummaryRollsEvery20() {
        val log = StudentShadowLog()
        var lines: List<String> = emptyList()
        repeat(20) { i ->
            lines = log.record(1000L + i * 500, 0.2f, -0.1f, VelCmd(0.48f, 0f, 0f, -2.9f), gate(i % 3 != 0), planner = VelCmd(0.5f, 0f, 0f, 3f), inferMs = 1.25)
            val su = JSONObject(lines.first())
            assertEquals("su", su.getString("k")); assertEquals(1000L + i * 500, su.getLong("t"))
            assertEquals(0.2, su.getDouble("a0"), 1e-9); assertEquals(-0.1, su.getDouble("a1"), 1e-9)
            assertEquals(0.48, su.getDouble("fwd"), 1e-9); assertEquals(-2.9, su.getDouble("yaw"), 1e-9)
            assertEquals(i % 3 != 0, su.getBoolean("ok")); assertEquals(if (i % 3 != 0) "ok" else "stop-active", su.getString("why"))
            assertEquals(0.5, su.getDouble("pl_fwd"), 1e-9); assertEquals(3.0, su.getDouble("pl_yaw"), 1e-9)
            assertTrue(su.getBoolean("agree")); assertEquals(1.25, su.getDouble("ms"), 0.06)   // ms is written with one decimal ("%.1f")
            assertEquals("only one line before the 20th", 1, lines.size - (if (i == 19) 1 else 0))
        }
        assertEquals(2, lines.size)                                       // 20th gated cycle adds the summary
        val sx = JSONObject(lines[1])
        assertEquals("sx", sx.getString("k")); assertEquals(20, sx.getInt("n"))
        assertEquals(20, sx.getInt("agree")); assertEquals(100, sx.getInt("pct"))          // agreement is fwd/yaw only; gate vetoes do not change it
    }

    @Test fun modelUnavailableLineIsParseable() {
        val j = JSONObject(StudentShadowLog().unavailable(500L))
        assertEquals("su", j.getString("k")); assertEquals(500L, j.getLong("t")); assertEquals("model-unavailable", j.getString("why"))
    }
}
