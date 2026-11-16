package com.ryan.dronerelay.pilot.core

import kotlin.math.hypot

/**
 * Velocity command in the AIRCRAFT BODY frame: fwd (+ forward) m/s, right (+ right) m/s, down (+ down) m/s, yawRate (+ clockwise) deg/s.
 * The sim trains in a north/east/down world frame; [Geo.nedToBody] converts using the heading, so the link always gets body-frame numbers.
 */
data class VelCmd(val fwd: Float, val right: Float, val down: Float, val yawRate: Float) {
    val horiz: Float get() = hypot(fwd, right)
    companion object { val ZERO = VelCmd(0f, 0f, 0f, 0f) }
}
