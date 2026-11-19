package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.PoseTrue
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * WEAVE-2R D-2 (t_17c7e9ca): the --capture bundle writer's pure parts — WEAVE-1/CAM-O layout
 * (weave1_capture.py contract): npy float32 LE metres with sky -> +inf, poses.tsv
 * 'step wall_ts x y z qw qx qy qz' z=DOWN with the bridge quat when present (yaw-only fallback
 * otherwise), frames.tsv 'idx name wall_ts', meta.json obstacles NED-down + run record.
 */
class Plan3dCaptureTest {
    private fun pose(quat: DoubleArray?) = PoseTrue(0L, 10.0f, 2.0f, -5.0f, 0f, 0f, 0f, 90.0f, quat)

    @Test fun posesTsv_usesBridgeQuat_whenPresent() {
        val line = Plan3dCapture.poseTsvLine(3L, 1234.5, pose(doubleArrayOf(0.7071068, 0.0, 0.0, 0.7071068)))
        assertEquals("3\t1234.500000\t10.0000\t2.0000\t5.0000\t0.707107 0.000000 0.000000 0.707107\n", line)
    }

    @Test fun posesTsv_fallsBackToYawQuaternion_whenBridgeQuatMissing() {
        val line = Plan3dCapture.poseTsvLine(-1L, 7.0, pose(null))
        val parts = line.trim().split("\t")
        assertEquals("-1", parts[0]); assertEquals("7.000000", parts[1])
        assertEquals("10.0000", parts[2]); assertEquals("2.0000", parts[3])
        assertEquals("5.0000", parts[4])   // z = DOWN metres
        val q = parts[5].split(" ").map { it.toDouble() }
        assertEquals(4, q.size)
        val norm = Math.sqrt(q.sumOf { it * it })
        assertEquals(1.0, norm, 1e-6)
        // 90° yaw about DOWN: qw = cos45, qz = sin45
        assertEquals(Math.sqrt(0.5), q[0], 1e-6); assertEquals(Math.sqrt(0.5), q[3], 1e-6)
    }

    @Test fun framesTsv_layout_is_idx_name_wallts() {
        assertEquals("12\tf_00012.jpg\t1700.500000\n", Plan3dCapture.frameTsvLine(12, 1700.5))
    }

    @Test fun npy_header_matches_numpy_v1_format_and_64byte_alignment() {
        val h = Plan3dCapture.npyFloat32Header(108, 192)
        assertEquals(0x93.toByte(), h[0])
        assertEquals("NUMPY", String(h, 1, 5))
        assertEquals(1.toByte(), h[6]); assertEquals(0.toByte(), h[7])
        val dl = (h[8].toInt() and 0xFF) or ((h[9].toInt() and 0xFF) shl 8)
        val dict = String(h, 10, dl)
        assertTrue(dict, dict.contains("'descr': '<f4'"))
        assertTrue(dict, dict.contains("'shape': (108, 192)"))
        assertEquals(' ', dict[d1(dict)])
        assertEquals((10 + dl) % 64, 0)   // data starts 64-byte aligned, like numpy.save
    }

    private fun d1(s: String) = s.length - 2   // index of the last space before '\n'

    @Test fun npy_values_float32_LE_metres_with_sky_as_positive_infinity() {
        val d = DepthFrame(0L, 2, 2, 1f, 1f, 1f, 1f,
            floatArrayOf(4.25f, Float.NaN, -1f, Float.POSITIVE_INFINITY))
        val bytes = Plan3dCapture.npyFloat32Bytes(d)
        assertEquals(16, bytes.size)
        val bb = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
        assertEquals(4.25f, bb.float, 0f)
        // NOTE: read each float ONCE (bb.float is a getFloat() call, not a cached value)
        for (k in 0 until 3) {
            val v = bb.float
            assertTrue("cell $k", v.isInfinite() && v > 0)
        }
    }

    @Test fun writeFrame_and_meta_layout_endToEnd() {
        val dir = File(System.getProperty("java.io.tmpdir"), "weave2r_cap_test_${System.nanoTime()}")
        try {
            dir.mkdirs(); File(dir, "frames").mkdirs(); File(dir, "depths").mkdirs()
            File(dir, "poses.tsv").writeText(Plan3dCapture.poseTsvLine(-1L, 1.0, pose(null)))
            val cap = Plan3dCapture.Reply(4242L, byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0xFF.toByte(), 0xD9.toByte()), 2000L)
            val dep = DepthFrame(0L, 2, 2, 1f, 1f, 1f, 1f, floatArrayOf(1f, 2f, 3f, Float.NaN))
            Plan3dCapture.writeFrame(dir, 0, cap, dep, pose(null))
            assertTrue(File(dir, "frames/f_00000.jpg").readBytes().contentEquals(cap.jpg))
            val npy = File(dir, "depths/step_00000_depth.npy").readBytes()
            // real numpy pads the v1.0 header to the NEXT multiple of 64 (a (2,2) dict tips
            // past 64 to 128 — same as numpy.save), so assert the rule, not a magic size
            assertEquals(Plan3dCapture.npyFloat32Header(2, 2).size + 16, npy.size)
            assertEquals(0, Plan3dCapture.npyFloat32Header(2, 2).size % 64)
            val poses = File(dir, "poses.tsv").readLines()
            assertEquals(2, poses.size)                    // boundary + one frame row
            assertEquals("0\t2.000000\t10.0000\t2.0000\t5.0000\t" + poses[1].split("\t")[5], poses[1])
            Plan3dCapture.writeMeta(dir, 5000, 0.15f, 1, 0, "arrived",
                listOf(Box(44.03f, 0.32f, -1.43f, 12f, 5f, 3f)))
            val meta = JSONObject(File(dir, "meta.json").readText())
            assertEquals(5000, meta.getJSONObject("run").getInt("seed"))
            assertEquals(0, meta.getJSONObject("run").getInt("leg_end_frame"))
            assertEquals(0.15, meta.getJSONObject("run").getDouble("ig_weight"), 1e-7)  // 0.15f widens
            val ob = meta.getJSONArray("obstacles").getJSONObject(0)
            assertEquals("box#0", ob.getString("kind"))
            assertEquals(44.03, ob.getDouble("cx"), 1e-4)   // NED, DOWN-positive (D-2: no z flip; float widening)
            assertEquals(-1.43, ob.getDouble("cz"), 1e-4)
            assertEquals(12.0, ob.getDouble("sx"), 1e-6)
        } finally {
            dir.deleteRecursively()
        }
    }
}
