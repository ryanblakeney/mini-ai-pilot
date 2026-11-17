package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.plan3d.parseDepthJson
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * t_bd5a3add: the `--rays` -> GridConfig mapping. raysX = N, raysY = N*9/16 must be
 * integer-exact at every size the bridge ships (16:9 of the 960x540 capture):
 * 64 -> 36 (the OLD GridConfig default, 3x subsampled on today's 192-wide D frame),
 * 96 -> 54, and the new 192 -> 108 default = ray-per-pixel on the FIX G D frame.
 * The second test pins the natural pure seam: parseDepthJson scales intrinsics to the
 * D frame's own w/h generically, so at rays = 192 the parsed DepthFrame dimensions
 * EQUAL the grid ray budget and the intrinsics stay exactly the DepthParse192x108Test
 * values (fx 480 -> 96) — no extra rays-vs-frame scaling step exists or is needed.
 */
class Plan3dGridConfigTest {

    @Test fun raysMapToGridConfigIntegerExact() {
        val c64 = plan3dGridConfig(64)
        assertEquals(64, c64.raysX); assertEquals(36, c64.raysY)
        val c96 = plan3dGridConfig(96)
        assertEquals(96, c96.raysX); assertEquals(54, c96.raysY)
        val c192 = plan3dGridConfig(192)
        assertEquals(192, c192.raysX); assertEquals(108, c192.raysY)
        // everything else stays at the frozen GridConfig defaults
        assertEquals(com.ryan.dronerelay.pilot.map.GridConfig().cell, c192.cell)
    }

    @Test fun nonPositiveRaysRejected() {
        assertThrows(IllegalArgumentException::class.java) { plan3dGridConfig(0) }
        assertThrows(IllegalArgumentException::class.java) { plan3dGridConfig(-8) }
    }

    @Test fun parsed192FrameMatchesDefaultGridAndKeepsExactIntrinsics() {
        val cfg = plan3dGridConfig(192)   // the runner default
        val w = cfg.raysX; val h = cfg.raysY
        val d = JSONArray()
        for (i in 0 until w * h) d.put(2.5)
        val js = JSONObject()
            .put("pv", 2).put("t", 1).put("cam", "FrontCamera")
            .put("w", w).put("h", h).put("fw", 960).put("fh", 540)
            .put("fx", 480.0).put("fy", 480.0).put("cx", 479.5).put("cy", 269.5)
            .put("fov_deg", 90).put("mode", "perspective").put("units", "m")
            .put("d", d).put("dmode", "median-4x4").toString()
        val f = parseDepthJson(js, recvMs = 11L)
        // ray-per-pixel: the parsed frame dims ARE the grid's ray budget at the default
        assertEquals(cfg.raysX, f.width)
        assertEquals(cfg.raysY, f.height)
        // intrinsics arrive in fw/fh space, scale by w/fw = h/fh = 0.2 — EXACT, same numbers
        // DepthParse192x108Test pins: no further rays-vs-frame rescale happens anywhere.
        assertEquals(96.0f, f.fx, 1e-5f)
        assertEquals(96.0f, f.fy, 1e-5f)
        assertEquals(95.9f, f.cx, 1e-5f)
        assertEquals(53.9f, f.cy, 1e-5f)
    }
}
