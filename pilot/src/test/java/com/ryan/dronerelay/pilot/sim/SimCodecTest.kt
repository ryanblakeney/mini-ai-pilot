package com.ryan.dronerelay.pilot.sim

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.DataInputStream
import java.io.EOFException
import java.io.IOException

class SimCodecTest {
    @Test fun frameByteExactSmallPayload() {
        val payload = "hi".toByteArray()
        val f = SimCodec.frame('T', payload)
        assertEquals(7, f.size)
        assertEquals('T'.code.toByte(), f[0])
        // length 2 big-endian: 00 00 00 02
        assertArrayEquals(byteArrayOf(0, 0, 0, 2), f.copyOfRange(1, 5))
        assertArrayEquals(payload, f.copyOfRange(5, 7))
    }

    @Test fun frameBigEndianLengthBoundary() {
        val payload = ByteArray(65536)
        val f = SimCodec.frame('V', payload)
        assertArrayEquals(byteArrayOf(0, 1, 0, 0), f.copyOfRange(1, 5))  // 65536 = 0x00010000
    }

    @Test fun roundTripReadAfterFrame() {
        val bytes = SimCodec.frame('T', """{"alt":5.0}""".toByteArray()) +
            SimCodec.frame('V', "{}".toByteArray())
        val inp = DataInputStream(ByteArrayInputStream(bytes))
        val (t1, p1) = inp.readFrameOr()
        assertEquals('T', t1)
        assertEquals("""{"alt":5.0}""", String(p1))
        val (t2, p2) = inp.readFrameOr()
        assertEquals('V', t2)
        assertEquals("{}", String(p2))
        assertNull(SimCodec.readFrame(inp))       // clean EOF after both frames
    }

    @Test fun cleanEofBeforeFirstByteIsNull() {
        assertNull(SimCodec.readFrame(DataInputStream(ByteArrayInputStream(byteArrayOf()))))
    }

    @Test fun eofMidFrameThrows() {
        val truncated = SimCodec.frame('T', "hello".toByteArray()).copyOfRange(0, 6)
        assertThrows(EOFException::class.java) { SimCodec.readFrame(DataInputStream(ByteArrayInputStream(truncated))) }
    }

    @Test fun bogusLengthThrows() {
        val neg = byteArrayOf('T'.code.toByte(), -1, -1, -1, -1)                       // len = -1
        assertThrows(IOException::class.java) { SimCodec.readFrame(DataInputStream(ByteArrayInputStream(neg))) }
        val huge = byteArrayOf('T'.code.toByte(), 0, 0x7F.toByte(), -1, -1)             // len = 0x7FFFFFFF > 8_000_000
        assertThrows(IOException::class.java) { SimCodec.readFrame(DataInputStream(ByteArrayInputStream(huge))) }
    }

    private fun DataInputStream.readFrameOr(): Pair<Char, ByteArray> =
        SimCodec.readFrame(this) ?: throw EOFException("unexpected clean EOF")
}
