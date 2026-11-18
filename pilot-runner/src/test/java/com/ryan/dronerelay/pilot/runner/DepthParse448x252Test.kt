package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.plan3d.parseDepthJson
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan

/**
 * PLAN-3Db camera parity (t_2875e54f): the bridge ships the DepthPerspective capture
 * NATIVELY — w = fw = 448, h = fh = 252 (dmode "native", pool factor 1x1) — so the runner's
 * sx = w/fw = sy = 1 and the intrinsics arrive already in grid pixel space:
 * fx = fy = 448 / (2 * tan(33.5 deg)) ~= 338.4, cx = 223.5, cy = 125.5 (pinhole_intrinsics
 * on the jsonc 448x252 @ fov 67 capture). The frame also carries 'cam_pitch_deg' = -15.0
 * (the gimbal, NEGATIVE = down), which parseDepthJson exposes as DepthFrame.camPitchDeg;
 * the field is OPTIONAL and defaults to 0f so every older fixture (e.g. DepthParse192x108Test)
 * keeps parsing unchanged.
 */
class DepthParse448x252Test {

    private fun dJson(withPitch: Boolean): String {
        val w = 448
        val h = 252
        val f = 448.0 / (2.0 * tan(Math.toRadians(33.5)))          // ~= 338.4
        val d = JSONArray()
        for (i in 0 until w * h) d.put(when (i) {
            0 -> 5.0
            1 -> -1.0                                              // all-invalid sentinel
            else -> 3.25
        })
        val j = JSONObject()
            .put("pv", 2).put("t", 1).put("cam", "FrontCamera")
            .put("w", w).put("h", h).put("fw", 448).put("fh", 252)
            .put("fx", f).put("fy", f).put("cx", 223.5).put("cy", 125.5)
            .put("fov_deg", 67).put("mode", "perspective").put("units", "m")
            .put("d", d).put("dmode", "native")
        if (withPitch) j.put("cam_pitch_deg", -15.0)
        return j.toString()
    }

    @Test fun nativeFrameParsesWithUnitScaleAndPitch() {
        val f = parseDepthJson(dJson(withPitch = true), recvMs = 11L)
        assertEquals(448, f.width)
        assertEquals(252, f.height)
        assertEquals(448 * 252, f.meters.size)
        val fx = (448.0 / (2.0 * tan(Math.toRadians(33.5)))).toFloat()
        // sx = sy = 1: fx arrives ~338.4 and stays 338.4 (NOT 96-style pooled scaling)
        assertEquals(fx, f.fx, 1e-4f)
        assertEquals(fx, f.fy, 1e-4f)
        assertEquals(223.5f, f.cx, 1e-4f)
        assertEquals(125.5f, f.cy, 1e-4f)                          // (252-1)/2 ~= 126
        assertEquals(-15.0f, f.camPitchDeg, 1e-6f)                 // gimbal reaches the frame
        // meters passthrough + invalid contract unchanged
        assertEquals(5.0f, f.at(0, 0), 1e-6f)
        assertTrue(f.at(0, 1).isNaN())
        assertEquals(3.25f, f.at(251, 447), 1e-6f)
    }

    @Test fun absentCamPitchFieldDefaultsToZero() {
        val f = parseDepthJson(dJson(withPitch = false), recvMs = 12L)
        assertEquals(0f, f.camPitchDeg, 0f)
        assertEquals(448 * 252, f.meters.size)
    }

    @Test fun plan3dGridConfig448YieldsRays448x252() {
        // --rays 448 (the new full-eval flag) -> raysY = 448*9/16 = 252: exactly the native
        // D frame height, so rays are one-per-pixel like the parsed frame dimensions.
        val cfg = plan3dGridConfig(448)
        assertEquals(448, cfg.raysX)
        assertEquals(252, cfg.raysY)                              // 448*9/16 = 252 exactly
    }
}
