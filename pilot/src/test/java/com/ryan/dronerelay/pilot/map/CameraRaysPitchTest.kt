package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.asin
import kotlin.math.tan

/**
 * PLAN-3Db camera parity (t_2875e54f): the sim camera matches the real phone rig —
 * gimbal pitched 15 deg DOWN, HFOV 67, depth frame 448x252. The bridge sends
 * cam_pitch_deg = -15.0 in every 'D' frame and the eval runner forwards it into
 * GridPose.camPitchDeg (convention: NEGATIVE = looking down, MapTypes).
 *
 * Pins that CameraRays.directions actually honours the pitch with the PLAN-3Db
 * intrinsics: fx = fy = 448 / (2 * tan(33.5 deg)) ~= 338.4, cx = 223.5,
 * cy = 125.5 (pinhole_intrinsics on the 448x252 @ 67 deg jsonc capture).
 * With raysX = 448 / raysY = 252 == frame size, CameraRays.pixelOf maps ray i to
 * pixel i exactly (ray-per-pixel), so row indices are pixel rows.
 */
class CameraRaysPitchTest {

    private val fx = 448.0 / (2.0 * tan(Math.toRadians(33.5)))     // ~= 338.4

    /** Depression angle BELOW horizontal (deg, + = down) of ray (row, col). */
    private fun downwardDeg(dirs: FloatArray, raysX: Int, row: Int, col: Int): Double {
        val k = 3 * (row * raysX + col)
        return Math.toDegrees(asin(dirs[k + 2].toDouble()))               // +z = DOWN (NED)
    }

    @Test fun centreRowRayLooks15DegDownWithPitchMinus15() {
        assertEquals(338.4, fx, 0.1)                               // fixture sanity
        val cfg = GridConfig(raysX = 448, raysY = 252)
        val frame = DepthFrame(0L, 448, 252, fx.toFloat(), fx.toFloat(), 223.5f, 125.5f,
            FloatArray(448 * 252) { 10f })
        val dirs = CameraRays.directions(GridPose(0L, 0f, 0f, -4.7f, 0f, -15f), frame, cfg)

        // Optical-axis row: cy = (252-1)/2 sits between rows 125 and 126; row 125 has v == 0
        // exactly, so its ray IS the optical axis: downward +z = sin(15 deg).
        assertEquals(15.0, downwardDeg(dirs, 448, 125, 223), 0.01)
        assertEquals(sin15, dirs[3 * (125 * 448 + 223) + 2], 1e-5f)
        // the other centre row is within a pixel of the axis
        assertEquals(15.0, downwardDeg(dirs, 448, 126, 224), 0.3)
    }

    @Test fun bottomRowRayIsSteeperAbout35DegDown() {
        val cfg = GridConfig(raysX = 448, raysY = 252)
        val frame = DepthFrame(0L, 448, 252, fx.toFloat(), fx.toFloat(), 223.5f, 125.5f,
            FloatArray(448 * 252) { 10f })
        val dirs = CameraRays.directions(GridPose(0L, 0f, 0f, -4.7f, 0f, -15f), frame, cfg)

        // vfov(448x252 @ 67 hfov, 16:9) = 2*atan(126/fx) ~= 40.9 deg; the BOTTOM ray sits at
        // the half-vfov below the optical axis: 15 + 20.4 ~= 35.4 deg below horizontal.
        val bottom = downwardDeg(dirs, 448, 251, 223)
        assertEquals(35.4, bottom, 0.3)
        val centre = downwardDeg(dirs, 448, 125, 223)
        assertTrue("bottom ray must be steeper than centre", bottom > centre + 15.0)
    }

    @Test fun pitchZeroKeepsOpticalAxisHorizontal() {
        // the old eval behavior (camPitchDeg 0): optical-axis row z ~= 0 — the contrast case the
        // two runner call-sites used to hardcode; PLAN-3Db now feeds the parsed -15 instead.
        val cfg = GridConfig(raysX = 448, raysY = 252)
        val frame = DepthFrame(0L, 448, 252, fx.toFloat(), fx.toFloat(), 223.5f, 125.5f,
            FloatArray(448 * 252) { 10f })
        val dirs = CameraRays.directions(GridPose(0L, 0f, 0f, -4.7f, 0f, 0f), frame, cfg)
        assertEquals(0.0, downwardDeg(dirs, 448, 125, 223), 0.01)
    }

    private companion object {
        // sin(15 deg) as the exact expected centre-ray z
        val sin15: Float = kotlin.math.sin(Math.toRadians(15.0)).toFloat()
    }
}
