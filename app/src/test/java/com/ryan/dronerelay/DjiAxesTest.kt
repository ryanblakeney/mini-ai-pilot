package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Test

/** Pins the DJI v4 velocity-mode mapping: pitch = Y (right / east), roll = X (forward / north). See DjiAxes. */
class DjiAxesTest {
    @Test fun forwardGoesToRollNotPitch() {
        val a = DjiAxes.body(fwd = 1f, right = 0f, down = 0f, yawRate = 0f)
        assertEquals("pitch (arg 1) must be the RIGHT velocity", 0f, a[0], 0f)
        assertEquals("roll (arg 2) must be the FORWARD velocity", 1f, a[1], 0f)
    }

    @Test fun rightGoesToPitch() {
        val a = DjiAxes.body(fwd = 0f, right = 0.5f, down = 0f, yawRate = 0f)
        assertEquals(0.5f, a[0], 0f); assertEquals(0f, a[1], 0f)
    }

    @Test fun northGoesToRollEastToPitch() {
        val a = DjiAxes.ground(vn = 2f, ve = -1f, vd = 0f, yawRate = 0f)
        assertEquals("pitch = east", -1f, a[0], 0f); assertEquals("roll = north", 2f, a[1], 0f)
    }

    @Test fun throttleIsUpPositiveAndYawPassesThrough() {
        val a = DjiAxes.ground(vn = 0f, ve = 0f, vd = 0.4f, yawRate = 15f)
        assertEquals(15f, a[2], 0f); assertEquals(-0.4f, a[3], 0f)
        val b = DjiAxes.body(fwd = 0f, right = 0f, down = -0.3f, yawRate = -10f)
        assertEquals(-10f, b[2], 0f); assertEquals(0.3f, b[3], 0f)
    }
}
