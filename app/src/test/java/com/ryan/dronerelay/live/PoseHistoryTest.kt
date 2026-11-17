package com.ryan.dronerelay.live

import org.junit.Assert.*
import org.junit.Test

class PoseHistoryTest {
    private fun fill(h: PoseHistory, from: Long, to: Long, step: Long = 100, vel: Double = 2.0, gimbal: Double = -10.0) {
        var t = from; while (t <= to) { h.add(LiveTestScene.tele(t, north = vel * (t - from) / 1000.0, velN = vel, gimbal = gimbal, yaw = 90.0 + t / 100.0)); t += step }
    }

    @Test fun nedFromLatLonAndAltitude() {
        val h = PoseHistory(); h.add(LiveTestScene.tele(0L, alt = 4.0, north = 0.0)); val s = h.add(LiveTestScene.tele(100L, alt = 4.0, north = 10.0))!!
        assertEquals(10f, s.north, 0.05f); assertEquals(0f, s.east, 0.05f); assertEquals(-4f, s.down, 1e-4f)
    }
    @Test fun interpolatesBetweenSamples_andWrapsYaw() {
        val h = PoseHistory(); h.add(LiveTestScene.tele(0L, yaw = 350.0, north = 0.0)); h.add(LiveTestScene.tele(1000L, yaw = 10.0, north = 10.0))
        val m = h.at(500L)!!
        assertEquals(5f, m.north, 0.05f); assertEquals(0f, ((m.yawDeg % 360f) + 360f) % 360f, 1f)         // 350 -> 10 passes through 0, not 180
    }
    @Test fun poseForAFrameUsesTheVideoLag() {
        val h = PoseHistory(videoLagMs = 200L); fill(h, 0L, 3000L, vel = 2.0)
        val p = h.gridPoseForFrame(2000L)!!
        assertEquals(2.0f * 1.8f, p.north, 0.1f)                                                           // telemetry from t = 1800 ms
        assertEquals(2000L, p.tMs)
    }
    @Test fun cameraPitchIsTheLiveGimbalNotAConstant() {
        val h = PoseHistory(); fill(h, 0L, 2000L, gimbal = -23.0)
        assertEquals(-23f, h.gridPoseForFrame(1500L)!!.camPitchDeg, 1e-3f)
        h.add(LiveTestScene.tele(2100L, gimbal = -45.0)); h.add(LiveTestScene.tele(2200L, gimbal = -45.0)); h.add(LiveTestScene.tele(2300L, gimbal = -45.0))
        assertEquals(-45f, h.gridPoseForFrame(2500L)!!.camPitchDeg, 1e-3f)
    }
    @Test fun outOfOrderAndBadFixesAreIgnored_andOldSamplesGiveNull() {
        val h = PoseHistory(); h.add(LiveTestScene.tele(1000L)); assertNull(h.add(LiveTestScene.tele(900L)))
        val bad = LiveTestScene.tele(1100L).copy(lat = 0.0, lon = 0.0); assertNull(h.add(bad))
        assertNull(h.at(10_000L)); assertNotNull(h.at(1200L))
    }
    @Test fun keepsBothPitchAndGimbalForTheLog() {
        val h = PoseHistory(); h.add(LiveTestScene.tele(0L, gimbal = -12.0).copy(pitch = 3.5, roll = -1.0)); val s = h.add(LiveTestScene.tele(100L, gimbal = -12.0).copy(pitch = 3.5, roll = -1.0))!!
        assertEquals(3.5f, s.pitchDeg, 1e-4f); assertEquals(-12f, s.gimbalPitchDeg, 1e-4f); assertEquals(-1f, s.rollDeg, 1e-4f)
    }
}
