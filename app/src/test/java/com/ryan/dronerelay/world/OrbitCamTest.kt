package com.ryan.dronerelay.world

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class OrbitCamTest {

    private val dronePos = doubleArrayOf(-1.0, 2.0, -3.5)
    private val droneQ = doubleArrayOf(0.99, 0.0, 0.0, 0.12)   // slight yaw right of north

    @Test fun chaseModeProjectsDroneAtCentre() {
        val cam = OrbitCam()
        cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(droneQ))
        assertTrue("snapBehind turns follow on", cam.follow)
        cam.focusOn(dronePos)
        val pr = cam.project(dronePos)
        assertTrue(pr.valid)
        assertTrue("x=${pr.xNdc}", abs(pr.xNdc) < 1e-9)
        assertTrue("y=${pr.yNdc}", abs(pr.yNdc) < 1e-9)
        assertTrue("depth in range", pr.depthClip > -1.0 && pr.depthClip < 1.0)
        // a point 5 m ahead of the chase view is also in front of the camera
        val yaw = OrbitCam.yawDegFromQuatWxyz(droneQ)
        val ahead = doubleArrayOf(
            dronePos[0] + 5.0 * Math.cos(Math.toRadians(yaw)),
            dronePos[1] + 5.0 * Math.sin(Math.toRadians(yaw)),
            dronePos[2]
        )
        assertTrue(cam.project(ahead).valid)
        // follow keeps focus glued: newer pose re-centres
        val newer = doubleArrayOf(4.0, -6.0, -1.0)
        cam.focusOn(newer)
        val pr2 = cam.project(newer)
        assertTrue(pr2.valid && abs(pr2.xNdc) < 1e-9 && abs(pr2.yNdc) < 1e-9)
    }

    @Test fun pointBehindCameraIsInvalid() {
        val cam = OrbitCam()
        cam.snapBehind(0.0)
        cam.focusOn(dronePos)
        val eye = cam.eyePos()
        val behind = doubleArrayOf(2 * eye[0] - dronePos[0], 2 * eye[1] - dronePos[1], 2 * eye[2] - dronePos[2])
        assertFalse(cam.project(behind).valid)
    }

    @Test fun distanceClampsToRange() {
        val cam = OrbitCam()
        cam.distM = 1.0
        assertEquals(3.0, cam.distM, 1e-12)
        cam.distM = 100.0
        assertEquals(40.0, cam.distM, 1e-12)
        cam.zoomBy(-100.0)
        assertEquals(3.0, cam.distM, 1e-12)
        cam.zoomBy(50.0)
        assertEquals(40.0, cam.distM, 1e-12)
        cam.distM = 12.0
        assertEquals(12.0, cam.distM, 1e-12)
    }

    @Test fun manualOrbitClearsFollow() {
        val cam = OrbitCam()
        cam.snapBehind(45.0)
        assertTrue(cam.follow)
        cam.orbit(5.0, 0.0)
        assertFalse("first manual orbit clears chase", cam.follow)
        cam.snapBehind(90.0)
        assertTrue(cam.follow)
        cam.orbit(5.0, 5.0)   // double-orbit gesture: follow stays off
        cam.orbit(5.0, -5.0)
        assertFalse(cam.follow)
        // focusOn after follow is cleared must not move focus
        val before = cam.focus.copyOf()
        cam.focusOn(doubleArrayOf(9.0, 9.0, 9.0))
        assertEquals(before[0], cam.focus[0], 0.0)
    }

    @Test fun matricesSane() {
        val cam = OrbitCam()
        val view = cam.view()
        assertEquals(16, view.size)
        val persp = cam.perspective(1.0)
        assertEquals(-1.0, persp[11], 1e-12)          // GL perspective signature
        assertEquals(0.0, persp[15], 1e-12)
        val f = 1.0 / Math.tan(Math.toRadians(60.0) / 2.0)
        assertEquals(f, persp[0], 1e-12)              // fovy 60 at aspect 1
        assertEquals(f, persp[5], 1e-12)
        // yaw convention: identity quaternion = north
        assertEquals(0.0, OrbitCam.yawDegFromQuatWxyz(doubleArrayOf(1.0, 0.0, 0.0, 0.0)), 1e-12)
        // eye sits distM from focus at the set pitch
        cam.orbit(0.0, 0.0)
        val eye = cam.eyePos()
        val d = Math.sqrt((0 until 3).sumOf { (eye[it] - cam.focus[it]) * (eye[it] - cam.focus[it]) })
        assertEquals(cam.distM, d, 1e-9)
    }
}
