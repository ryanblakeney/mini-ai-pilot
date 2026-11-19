package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

/**
 * noseConeAlign (FOL-1b nose-on-target yaw bias) — the smooth cone-centring gradient sharing
 * visibility()'s camera frame (pose + forward*camOffM, yaw-then-pitch NED, pitch negative = down)
 * minus the LOS march, pinned numerically.
 */
class ScoringNoseBiasTest {

    private val cam = FollowCam(67f, -15f)          // bridge-rig default: 448x252, gimbal down 15 deg
    private val cruise = RoutePoint(0f, 0f, -4.7f)

    @Test fun deadOnOpticalAxisScoresOne() {
        // flat cam, target straight ahead at camera height: az = elev = 0 -> 1
        val flat = FollowCam(67f, 0f)
        assertEquals(1f, noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(5f, 0f, 0f), flat), 1e-5f)
    }

    @Test fun deadOnDefaultPitchedCamScoresOne() {
        // point ON the -15 deg pitched optical axis: cam at (0.3, 0, -4.7), axis f = (cos15, 0, +sin15)
        val rd = Math.toRadians(-15.0)
        val fN = cos(rd).toFloat()
        val fD = (-sin(rd)).toFloat()                 // pitch neg = down => fD > 0 (down positive)
        val goal = RoutePoint(0.3f + 6f * fN, 0f, -4.7f + 6f * fD)
        assertEquals(1f, noseConeAlign(cruise, 0f, goal, cam), 1e-4f)
    }

    @Test fun sideTargetNinetyDegreesOutScoresZero() {
        // 5 m east, 1 m north: az ~ 79 deg >> hHalf 33.5 -> 0 (still ahead of the camera plane)
        assertEquals(0f, noseConeAlign(cruise, 0f, RoutePoint(1f, 5f, -4.7f), cam), 0f)
    }

    @Test fun targetBehindCameraPlaneScoresZero() {
        assertEquals(0f, noseConeAlign(cruise, 0f, RoutePoint(-5f, 0f, -4.7f), cam), 0f)  // due south
    }

    @Test fun halfwayToConeEdgeIsHalf() {
        val flat = FollowCam(67f, 0f)
        val hHalf = Math.toRadians(33.5)
        val east = (5.0 * tan(hHalf / 2.0)).toFloat()     // az = exactly hHalf/2 seen from camN=0.3
        val v = noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(0.3f + 5f, east, 0f), flat)
        assertEquals(0.5f, v, 1e-3f)
    }

    @Test fun pastConeEdgeScoresZero() {
        val flat = FollowCam(67f, 0f)
        val east = (5.0 * tan(Math.toRadians(40.0))).toFloat()   // az = 40 deg > 33.5 half
        assertEquals(0f, noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(5.3f, east, 0f), flat), 0f)
    }

    @Test fun leftRightSymmetric() {
        val flat = FollowCam(67f, 0f)
        val east = (5.0 * tan(Math.toRadians(20.0))).toFloat()
        val r = noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(5.3f, east, 0f), flat)
        val l = noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(5.3f, -east, 0f), flat)
        assertEquals(r, l, 1e-6f)
        assertEquals(1f - 20f / 33.5f, r, 1e-3f)        // linear falloff pinned on both sides
    }

    @Test fun coneFallsOffMonotonicallyWithAz() {
        val flat = FollowCam(67f, 0f)
        var prev = 1.01f
        for (deg in listOf(0.0, 8.0, 16.0, 24.0, 32.0)) {
            val east = (5.0 * tan(Math.toRadians(deg))).toFloat()
            val v = noseConeAlign(RoutePoint(0f, 0f, 0f), 0f, RoutePoint(5.3f, east, 0f), flat)
            check(v < prev) { "expected monotone decrease at $deg deg, got $v after $prev" }
            prev = v
        }
    }
}
