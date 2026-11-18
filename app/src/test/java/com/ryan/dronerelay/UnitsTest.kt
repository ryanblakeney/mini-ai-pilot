package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Test

/** 0.15.7: US units on screen (display only). */
class UnitsTest {
    @Test fun conversions() {
        assertEquals("5 ft", Units.dist(1.5)); assertEquals("50 ft", Units.dist(15.24)); assertEquals("-- ft", Units.dist(Double.NaN))
        assertEquals("6.7 mph", Units.speed(3.0)); assertEquals("+2.2 mph", Units.vspeed(1.0))
        assertEquals("68°F", Units.temp(20.0))
    }
}
