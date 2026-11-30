package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * K-18 acceptance test A: the shipped follow_v2_policy.onnx re-scored on the JVM (desktop ORT 1.20.0)
 * must match the python-ORT (1.31.1) expectations on 64 real stacked dataset rows: max_abs < 1e-4.
 * Plus: FollowV2Obs + FrameStack reproduce the EXACT stack_frames semantics (oldest-first, zero pad).
 */
class K18ObsParityTest {

    private val modelShaExpected = "e6f7cc380152480e8bde367a394884a16fb3fc459cc9c4f91a72db183289835b"

    @Test
    fun onnxParityJvmVsPython() {
        val meta = DesktopOrt.testResourceText("k18/k18_meta.json")
        val csv = DesktopOrt.testResourceText("k18/parity_rows.csv")
        // the shipped model's sha is fixed at card time — assert the fixture copy AND the generation meta agree
        val shaOfCopy = DesktopOrt.sha256(DesktopOrt::class.java.classLoader!!.getResourceAsStream("k18/follow_v2_policy.onnx").readBytes())
        assertEquals("fixture onnx sha must match the shipped model", modelShaExpected, shaOfCopy)
        assertTrue("meta must carry the model sha", meta.contains(modelShaExpected))
        assertTrue("meta must carry the fixed seed", meta.contains("\"seed\": 20261130"))

        val ort = DesktopOrt.fromTestResource("k18/follow_v2_policy.onnx")
        var maxAbs = 0.0
        var rows = 0
        for (line in csv.lineSequence().filter { it.isNotBlank() }) {
            val v = line.split(',').map { it.toDouble() }
            assertEquals("row must be 93 obs + 3 action", 96, v.size)
            val x = FloatArray(93) { v[it].toFloat() }
            val expected = DoubleArray(3) { v[93 + it] }
            val out = ort.run(x)
            assertEquals(3, out.size)
            for (d in 0..2) {
                val diff = Math.abs(out[d].toDouble() - expected[d])
                if (diff > maxAbs) maxAbs = diff
            }
            rows++
        }
        assertEquals(64, rows)
        println("K18ObsParityTest: rows=$rows ort_jvm=${ort.version} max_abs_diff=$maxAbs")
        assertTrue("ONNX parity max_abs $maxAbs must be < 1e-4", maxAbs < 1e-4)
    }

    @Test
    fun frameStackZeroPadAndOrder() {
        // synthetic episode: obs(t) = [t, t, ..., t]; expected slot j = tick j (oldest first), zero before start
        val fs = FrameStack()
        fun obs(t: Int) = FloatArray(FollowV2Obs.DIM) { t.toFloat() }
        for (t in 0 until 6) {
            val x = fs.stackAndPush(obs(t))
            assertEquals(93, x.size)
            for (k in 0..2) {
                val j = t - (2 - k)
                val want = if (j >= 0) j.toFloat() else 0f
                for (d in 0 until FollowV2Obs.DIM) {
                    assertEquals("tick $t slot $k dim $d", want, x[k * FollowV2Obs.DIM + d], 0f)
                }
            }
        }
        fs.reset()   // episode reset: padding again
        val x = fs.stackAndPush(obs(9))
        for (d in 0 until 2 * FollowV2Obs.DIM) assertEquals("reset zero-pads older slots", 0f, x[d], 0f)
        for (d in 0 until FollowV2Obs.DIM) assertEquals(9f, x[2 * FollowV2Obs.DIM + d], 0f)
    }
}
