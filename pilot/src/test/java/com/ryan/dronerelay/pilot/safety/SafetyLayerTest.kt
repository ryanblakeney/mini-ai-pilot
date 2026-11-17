package com.ryan.dronerelay.pilot.safety

import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.*
import org.junit.Test

class SafetyTest {
    private fun inp(now: Long, alt: Float = 10f, n: Float = 0f, e: Float = 0f, hd: Float = 0f, batt: Int = 80, ob: ObstacleInfo? = null, telem: Long = now) =
        SafetyInput(now, now, telem, alt, n, e, hd, batt, ob, true)

    @Test fun clipsSpeed() {
        val s = SafetyLayer(SafetyConfig(accelHoriz = 100f))
        val r = s.filter(VelCmd(3f, 4f, 0f, 0f), inp(1000))
        assertEquals(1.0f, r.cmd.horiz, 0.01f)
    }
    @Test fun slewLimitsJerk() {
        val s = SafetyLayer()
        s.filter(VelCmd.ZERO, inp(1000))
        val r = s.filter(VelCmd(1f, 0f, 0f, 0f), inp(1050))     // 50 ms later at 1 m/s^2 -> at most 0.05 m/s
        assertTrue(r.cmd.fwd <= 0.06f)
    }
    @Test fun telemetryLossHoversAndReleases() {
        val s = SafetyLayer()
        val r = s.filter(VelCmd(1f, 0f, 0f, 0f), inp(5000, telem = 1000))
        assertEquals(SafetyAction.HOVER, r.action); assertEquals(VelCmd.ZERO, r.cmd)
    }
    @Test fun lowBatteryAsksForReturnHome() {
        val r = SafetyLayer().filter(VelCmd(1f, 0f, 0f, 0f), inp(1000, batt = 20))
        assertEquals(SafetyAction.RTH, r.action); assertEquals(VelCmd.ZERO, r.cmd)
    }
    @Test fun ceilingAndFloor() {
        val s = SafetyLayer(SafetyConfig(accelVert = 100f))
        assertEquals(0f, s.filter(VelCmd(0f, 0f, -0.5f, 0f), inp(1000, alt = 30f)).cmd.down, 0.001f)  // up at the ceiling blocked
        assertEquals(0f, SafetyLayer(SafetyConfig(accelVert = 100f)).filter(VelCmd(0f, 0f, 0.5f, 0f), inp(1000, alt = 1.0f)).cmd.down, 0.001f) // down at the floor blocked
    }
    @Test fun geofenceBlocksOutwardKeepsInward() {
        val cfg = SafetyConfig(accelHoriz = 100f)
        // 50 m north of home, facing north: forward = outward -> removed
        assertEquals(0f, SafetyLayer(cfg).filter(VelCmd(1f, 0f, 0f, 0f), inp(1000, n = 50f, hd = 0f)).cmd.fwd, 0.01f)
        // same place facing south: forward = inward -> allowed
        assertTrue(SafetyLayer(cfg).filter(VelCmd(1f, 0f, 0f, 0f), inp(1000, n = 50f, hd = 180f)).cmd.fwd > 0.9f)
    }
    @Test fun obstacleStopsForwardOnly() {
        val cfg = SafetyConfig(accelHoriz = 100f)
        val ob = ObstacleInfo(0.9f, 0f, 0f, 1000)
        assertEquals(0f, SafetyLayer(cfg).filter(VelCmd(1f, 0f, 0f, 0f), inp(1000, ob = ob)).cmd.fwd, 0.01f)
        assertEquals(-0.5f, SafetyLayer(cfg).filter(VelCmd(-0.5f, 0f, 0f, 0f), inp(1000, ob = ob)).cmd.fwd, 0.01f)   // backing away is allowed
    }
    @Test fun staleDepthIgnored() {
        val cfg = SafetyConfig(accelHoriz = 100f)
        val old = ObstacleInfo(0.9f, 0f, 0f, 0)
        assertTrue(SafetyLayer(cfg).filter(VelCmd(1f, 0f, 0f, 0f), inp(10_000, ob = old)).cmd.fwd > 0.9f)
    }
    @Test fun neverAddsMotion() {
        val s = SafetyLayer(SafetyConfig(accelHoriz = 100f, accelVert = 100f, accelYaw = 1000f))
        val p = VelCmd(0.3f, -0.2f, 0.1f, 10f)
        val r = s.filter(p, inp(1000)).cmd
        assertTrue(Math.abs(r.fwd) <= 0.3f + 1e-4 && Math.abs(r.right) <= 0.2f + 1e-4 && Math.abs(r.down) <= 0.1f + 1e-4 && Math.abs(r.yawRate) <= 10f + 1e-4)
    }
}
