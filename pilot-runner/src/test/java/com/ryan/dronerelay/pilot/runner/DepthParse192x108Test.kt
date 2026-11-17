package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.plan3d.parseDepthJson
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX G: the bridge 'D' frame now ships w=192 / h=108 (5x5 px cells of the
 * 960x540 capture — 3x finer than the retired 64x36 grid) with the block-MEDIAN
 * pool in "d" (dmode "median-4x4") and intrinsics STILL in full-frame (fw x fh)
 * pixel space. parseDepthJson is generic in w/h: it derives sx = w/fw and
 * sy = h/fh from the frame itself, so for the real FIX G geometry
 * sx = 192/960 = 0.2, sy = 108/540 = 0.2 and fx 480 -> 480*0.2 = 96 on the
 * grid. This pins that contract end-to-end (dims, length check, first-cell
 * passthrough, -1.0 -> NaN, and the exact intrinsic scaling).
 */
class DepthParse192x108Test {

    @Test fun dFrame192x108ParsesWithFwFhSpaceIntrinsics() {
        val w = 192
        val h = 108
        val d = JSONArray()
        for (i in 0 until w * h) d.put(when (i) {
            0 -> 5.0        // pole-distance style first cell
            1 -> -1.0       // all-invalid block sentinel
            else -> 3.25
        })
        val js = JSONObject()
            .put("pv", 2).put("t", 1).put("cam", "FrontCamera")
            .put("w", w).put("h", h).put("fw", 960).put("fh", 540)
            .put("fx", 480.0).put("fy", 480.0).put("cx", 479.5).put("cy", 269.5)
            .put("fov_deg", 90).put("mode", "perspective").put("units", "m")
            .put("d", d).put("dmode", "median-4x4").toString()
        val f = parseDepthJson(js, recvMs = 7L)

        assertEquals(192, f.width)
        assertEquals(108, f.height)
        assertEquals(w * h, f.meters.size)

        // sx = 192/960 = 0.2 ; sy = 108/540 = 0.2 — intrinsics arrive in
        // fw/fh space and scale onto the grid: fx 480 -> 96, fy 480 -> 96,
        // cx 479.5 -> 95.9, cy 269.5 -> 53.9.
        assertEquals(96.0f, f.fx, 1e-5f)
        assertEquals(96.0f, f.fy, 1e-5f)
        assertEquals(95.9f, f.cx, 1e-5f)
        assertEquals(53.9f, f.cy, 1e-5f)

        // meters passthrough, row-major; -1.0 (all-invalid) -> NaN as always
        assertEquals(5.0f, f.at(0, 0), 1e-6f)
        assertTrue(f.at(0, 1).isNaN())
        assertEquals(3.25f, f.at(1, 0), 1e-6f)   // row 1 starts at index 192
        assertEquals(3.25f, f.at(h - 1, w - 1), 1e-6f)
    }
}
