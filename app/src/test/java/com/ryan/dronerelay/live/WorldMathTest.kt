package com.ryan.dronerelay.live

import org.junit.Assert.*
import org.junit.Test
import java.nio.ByteBuffer

class WorldMathTest {
    /** A pole: 0.5 m wide (2 cells), 4 m tall, 10 m north of the aircraft (aircraft 3 m up). */
    private fun pole(): FloatArray {
        val l = ArrayList<Float>()
        for (e in 0..1) for (d in 0..15) { l += 10.1f; l += e * 0.25f + 0.1f; l += -(d * 0.25f) } ; return l.toFloatArray()   // up from the ground (d=0) to 3.75 m
    }
    @Test fun nearestObstacleAheadHasDistanceWidthAndHeightInMetres() {
        val o = WorldMath.nearestAhead(pole(), 0f, 0f, -3f, 0f)!!
        assertEquals(10.1f, o.distM, 0.2f); assertEquals(0.5f, o.widthM, 0.15f); assertEquals(4.0f, o.heightM, 0.3f)
        assertEquals(0.75f, o.topAboveAircraftM, 0.3f)                                                           // top at 3.75 m, aircraft at 3 m
    }
    @Test fun behindAndOutsideTheCorridorIsIgnored() {
        assertNull(WorldMath.nearestAhead(pole(), 0f, 0f, -3f, 180f))                                            // facing away
        assertNull(WorldMath.nearestAhead(pole(), 0f, 8f, -3f, 0f))                                              // 8 m off to the side
        assertNull(WorldMath.nearestAhead(FloatArray(0), 0f, 0f, 0f, 0f))
    }
    @Test fun headingRotatesTheFrame() {
        val o = WorldMath.nearestAhead(pole(), 10.1f - 10f, 0.1f - 9f, -3f, 90f)   // now the pole is to the aircraft's left side -> not ahead
        assertNull(o)
        val east = WorldMath.nearestAhead(floatArrayOf(0.1f, 12.1f, -3f, 0.1f, 12.35f, -3f), 0f, 0f, -3f, 90f)!!                // facing east, wall 12 m east
        assertEquals(12.1f, east.distM, 0.3f)
    }
    @Test fun grayConverterSamplesTheYPlaneOnly() {
        val src = ByteArray(640 * 360 * 3 / 2) { 7 }; for (y in 0 until 360) for (x in 0 until 640) src[y * 640 + x] = ((x / 2) % 100).toByte()
        val out = ByteArray(320 * 180)
        assertTrue(GrayConverter.toGray(ByteBuffer.wrap(src), 640, 360, 320, 180, out))
        assertEquals(0, out[0].toInt()); assertEquals(10, out[10].toInt()); assertEquals(((319 * 2 / 2) % 100), out[319].toInt())
        assertFalse(GrayConverter.toGray(ByteBuffer.wrap(ByteArray(100)), 640, 360, 320, 180, out))               // short buffer: refused
    }
}
