package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * K-18 stop shield: a 1.0 m/s command toward a wall 2.0 m away scales to stop_v(2.0) computed from the
 * frozen formula; the shield NEVER scales up; down/yaw are never touched; no home => pass-through.
 */
class K18StopShieldTest {

    private val t0 = 5_000L

    @Test
    fun commandTowardWall2mScalesToStopV() {
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(2f, 0f, 1.5f, t0)))
        val cmd = VelCmd(1.0f, 0f, -0.1f, 12f)                     // 1 m/s north (heading north), up + yaw
        val s = StopShield.scale(cmd, occ, 0f, 0f, 0.0, true)
        val vOk = StopShield.stopV(2.0)
        // formula value (python): -0.2275 + 0.35*sqrt(0.4225 + 5.7143*(2.0-0.764))
        assertEquals(-0.2275 + 0.35 * Math.sqrt(0.4225 + 5.7143 * 1.236), vOk, 1e-12)
        assertTrue("expected shielded", s.shielded)
        val speed = hypot(s.cmd.fwd, s.cmd.right)
        assertTrue("scaled speed $speed must be <= stop_v(2.0)=$vOk", speed <= vOk + 1e-5)
        assertTrue("scaled speed must be a real reduction, not noise", speed in (vOk - 1e-4)..(vOk + 1e-4))
        assertEquals("down untouched", -0.1f, s.cmd.down, 0f)
        assertEquals("yaw untouched", 12f, s.cmd.yawRate, 0f)
        assertTrue("fwd must remain >= 0", s.cmd.fwd >= 0f)
    }

    @Test
    fun neverScalesUp() {
        val cmd = VelCmd(0.1f, 0f, 0f, 0f)                          // well under any stop_v
        val s = StopShield.scale(cmd, OccMap(), 0f, 0f, 0.0, true)
        assertFalse("nothing within RMAX -> not shielded", s.shielded)
        assertEquals(0.1f, s.cmd.fwd, 0f)
        // slow cmd with a near wall but stop_v larger than the cmd: unchanged
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(2f, 0f, 1.5f, t0)))
        val s2 = StopShield.scale(VelCmd(0.3f, 0f, 0f, 0f), occ, 0f, 0f, 0.0, true)   // 0.3 < stop_v(2)=0.75
        assertFalse(s2.shielded)
        assertEquals(0.3f, s2.cmd.fwd, 0f)
    }

    @Test
    fun tinySpeedAndNoHomePassThrough() {
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(0.5f, 0f, 1f, t0)))             // wall basically on top
        val s = StopShield.scale(VelCmd(0.005f, 0f, 0f, 0f), occ, 0f, 0f, 0.0, true)
        assertFalse(s.shielded)
        val s2 = StopShield.scale(VelCmd(1f, 0f, 0f, 0f), occ, 0f, 0f, 0.0, homeKnown = false)
        assertFalse("no home position -> shield cannot run", s2.shielded)
        assertEquals(1f, s2.cmd.fwd, 0f)
    }

    @Test
    fun fullStopWhenBlockedPointBlanketBeam() {
        // dense confirmed points every half metre out to 1 m: clear < R_SAFE -> stop_v = 0 -> full stop
        val occ = OccMap()
        occ.addCloud((0 until 4).map { OccPoint(0.5f + it * 0.25f, (it % 2) * 0.05f, 1f, t0) })
        val s = StopShield.scale(VelCmd(0.9f, 0f, 0f, 5f), occ, 0f, 0f, 0.0, true)
        assertTrue(s.shielded)
        assertEquals(0f, hypot(s.cmd.fwd, s.cmd.right), 1e-6f)
        assertEquals(5f, s.cmd.yawRate, 0f)                          // even a ground stop keeps yaw authority
    }
}
