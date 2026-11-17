package com.ryan.dronerelay.pilot.plan3d

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** D-JSON -> DepthFrame parsing: intrinsics scaled 960x540 -> 64x36, invalid <=0 -> NaN. */
class BridgeJsonTest {

    private val sample = """{"pv":2,"t":1699999999000,"cam":"front","w":4,"h":2,"fw":960,"fh":540,
        |"fx":480.0,"fy":270.0,"cx":480.0,"cy":270.0,"fov_deg":90,"mode":"perspective","units":"m",
        |"d":[3.50,-1.0,2.25,7.10,0.0,1.20,15.00,4.00]}""".trimMargin()

    @Test fun scaledIntrinsicsMatchGridRatio() {
        val f = parseDepthJson(sample, recvMs = 4242L)
        assertEquals(4, f.width); assertEquals(2, f.height)
        // fx 480 * 4/960 = 2.0 ; fy 270 * 2/540 = 1.0 ; cx/cy likewise
        assertEquals(2.0f, f.fx, 1e-6f)
        assertEquals(1.0f, f.fy, 1e-6f)
        assertEquals(2.0f, f.cx, 1e-6f)
        assertEquals(1.0f, f.cy, 1e-6f)
        assertEquals(4242L, f.tMs)   // LOCAL receive stamp, never the bridge t
    }

    @Test fun metersRowMajorWithNaNMapping() {
        val f = parseDepthJson(sample, recvMs = 1L)
        assertEquals(8, f.meters.size)
        assertEquals(3.50f, f.at(0, 0), 1e-6f)
        assertTrue(f.at(0, 1).isNaN())        // -1.0 (all-invalid block)
        assertEquals(2.25f, f.at(0, 2), 1e-6f)
        assertEquals(7.10f, f.at(0, 3), 1e-6f)
        assertTrue(f.at(1, 0).isNaN())        // 0.0 is invalid too
        assertEquals(1.20f, f.at(1, 1), 1e-6f)
        assertEquals(15.00f, f.at(1, 2), 1e-6f)
        assertEquals(4.00f, f.at(1, 3), 1e-6f)
    }

    @Test fun poseTrueBlockIsUsedWithLocalStamp() {
        val js = """{"pv":2,"t":111,"true":{"n":3.5,"e":-2.0,"alt":4.7,"vn":0.5,"ve":0.0,"vd":-0.1,
            |"yaw_deg":1.5,"pitch_deg":0.0,"roll_deg":0.0},"dji":{"alt":999}}""".trimMargin()
        val p = parsePoseTrue(js, recvMs = 777L)
        assertEquals(777L, p.tMs)
        assertEquals(3.5f, p.north, 1e-6f); assertEquals(-2.0f, p.east, 1e-6f)
        assertEquals(4.7f, p.alt, 1e-6f); assertEquals(-4.7f, p.down, 1e-6f)
        assertEquals(0.5f, p.velN, 1e-6f); assertEquals(-0.1f, p.velD, 1e-6f)
        assertEquals(1.5f, p.yawDeg, 1e-6f)
    }

    /** FIX F: the bridge now sends "d" as the p10 block pool (thin obstacles survive) plus the
     *  legacy median as "dmed"; the DepthFrame that feeds the grid MUST carry the "d" values. */
    @Test fun depthGridUsesDPoolNotDmed() {
        val d = doubleArrayOf(2.10, -1.0, 2.25, 7.10, 0.0, 1.20, 15.00, 4.00)
        val dmed = doubleArrayOf(9.90, 8.80, 7.70, 6.60, 5.50, 4.40, 3.30, 2.20)
        val dj = JSONArray(); val mj = JSONArray()
        for (i in d.indices) { dj.put(d[i]); mj.put(dmed[i]) }
        val js = JSONObject().put("w", 4).put("h", 2).put("fw", 960).put("fh", 540)
            .put("fx", 480.0).put("fy", 270.0).put("cx", 480.0).put("cy", 270.0)
            .put("d", dj).put("dmed", mj).put("dmode", "p10").toString()
        val f = parseDepthJson(js, recvMs = 9L)
        assertEquals(8, f.meters.size)
        for (i in d.indices) {
            val v = f.meters[i]
            if (d[i] <= 0.0) {
                assertTrue("cell $i from d=${d[i]} must be NaN (dmed must not rescue it)", v.isNaN())
            } else {
                assertEquals("cell $i must be the d value, not dmed", d[i].toFloat(), v, 1e-6f)
            }
            if (!v.isNaN()) assertNotEquals("cell $i must not equal its dmed value", dmed[i].toFloat(), v, 1e-6f)
        }
    }

    @Test fun fullFrame64GridScale() {
        // real bridge geometry: 960x540 capture, 64x36 grid, fx = 480 (90 deg fov) -> 32 on grid
        val w = 64; val h = 36
        val d = JSONArray()
        for (i in 0 until w * h) d.put(1.0)
        val js = JSONObject().put("w", w).put("h", h).put("fw", 960).put("fh", 540)
            .put("fx", 480.0).put("fy", 480.0).put("cx", 480.0).put("cy", 270.0).put("d", d).toString()
        val f = parseDepthJson(js, recvMs = 5L)
        assertEquals(32.0f, f.fx, 1e-5f)          // 480 * 64/960
        assertEquals(32.0f, f.fy, 1e-5f)          // 480 * 36/540
        assertEquals(32.0f, f.cx, 1e-5f)
        assertEquals(18.0f, f.cy, 1e-5f)          // 270 * 36/540
    }

    @Test fun obstaclesArrayParsesToBoxes() {
        val arr = JSONArray("""[{"kind":"block","cx":1.0,"cy":-2.0,"cz":-4.7,"sx":0.8,"sy":0.8,"sz":5.0}]""")
        val boxes = boxesFromJsonArray(arr)
        assertEquals(1, boxes.size)
        val b = boxes[0]
        assertEquals(1.0f, b.north, 1e-6f); assertEquals(-2.0f, b.east, 1e-6f); assertEquals(-4.7f, b.down, 1e-6f)
        assertEquals(0.6f, b.nMin, 1e-6f); assertEquals(1.4f, b.nMax, 1e-6f)
    }
}
