package com.ryan.dronerelay.pilot.map

import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Depth pixel -> world ray directions (MAP1_GUIDE.md step 5, convention in M5_DESIGN §4):
 * subsample the depth frame to cfg.raysY x cfg.raysX unit directions in the world NED frame,
 * row-major, FloatArray(3 * raysX * raysY).
 */
object CameraRays {
    /** Pinhole convention: pixel (row, col) is centred at (col + 0.5, row + 0.5) and cx, cy are the optical centre in that
     *  same system (cx = width / 2 for a centred lens) — the convention COLMAP, OpenCV-calibrated intrinsics and the fixture generator use.
     *  Sampled pixel index along one axis: ray i of n over an image of `size` pixels (clamped to size-1). */
    fun pixelOf(i: Int, n: Int, size: Int): Int = minOf(size - 1, ((i + 0.5) * size / n).toInt())

    fun directions(pose: GridPose, frame: DepthFrame, cfg: GridConfig): FloatArray {
        val psi = Math.toRadians(pose.yawDeg.toDouble()); val b = Math.toRadians(pose.camPitchDeg.toDouble())
        // forward f, right r, camera-down dcam = f x r  (NED: x north, y east, z down)
        val fx = cos(psi) * cos(b); val fy = sin(psi) * cos(b); val fz = -sin(b)
        val rx = -sin(psi); val ry = cos(psi); val rz = 0.0
        val dx = fy * rz - fz * ry; val dy = fz * rx - fx * rz; val dz = fx * ry - fy * rx
        val out = FloatArray(3 * cfg.raysX * cfg.raysY)
        var k = 0
        for (ri in 0 until cfg.raysY) {
            val row = pixelOf(ri, cfg.raysY, frame.height); val v = (row + 0.5f - frame.cy) / frame.fy
            for (ci in 0 until cfg.raysX) {
                val col = pixelOf(ci, cfg.raysX, frame.width); val u = (col + 0.5f - frame.cx) / frame.fx
                val x = u * rx + v * dx + fx; val y = u * ry + v * dy + fy; val z = u * rz + v * dz + fz
                val inv = 1.0 / sqrt(x * x + y * y + z * z)
                out[k++] = (x * inv).toFloat(); out[k++] = (y * inv).toFloat(); out[k++] = (z * inv).toFloat()
            }
        }
        return out
    }
}
