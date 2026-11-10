package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.io.ByteArrayInputStream

/** JVM tests for the PC control link pieces: WsCodec, PcContract and the PcWatchdog state machine. */
class PcLinkTest {

    // ---------------------------------------------------------------- WsCodec

    @Test fun acceptKeyMatchesRfc6455Example() {
        assertEquals("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=", WsCodec.acceptKey("dGhlIHNhbXBsZSBub25jZQ=="))
    }

    /** Build a masked client->server frame the way a browser would, so readFrame's unmasking is actually exercised. */
    private fun maskedFrame(opcode: Int, payload: ByteArray, maskKey: ByteArray = byteArrayOf(0x37, 0x7a, 0x0e, 0x1f)): ByteArray {
        val out = java.io.ByteArrayOutputStream()
        out.write(0x80 or opcode)
        when {
            payload.size <= 125 -> out.write(0x80 or payload.size)
            payload.size <= 0xFFFF -> { out.write(0x80 or 126); out.write(payload.size ushr 8); out.write(payload.size and 0xFF) }
            else -> { out.write(0x80 or 127); for (i in 7 downTo 0) out.write((payload.size.toLong() shr (8 * i)).toInt() and 0xFF) }
        }
        out.write(maskKey)
        for (i in payload.indices) out.write((payload[i].toInt() xor maskKey[i % 4].toInt()) and 0xFF)
        return out.toByteArray()
    }

    @Test fun shortTextFrameRoundTrip() {
        val raw = maskedFrame(0x1, "hello pc link".toByteArray())
        val f = WsCodec.readFrame(ByteArrayInputStream(raw))
        assertTrue(f is WsCodec.WsFrame.Text)
        assertEquals("hello pc link", (f as WsCodec.WsFrame.Text).text)
    }

    @Test fun longTextFrameRoundTrip16BitLength() {
        val text = "x".repeat(300)                                  // 16-bit extended length form
        val f = WsCodec.readFrame(ByteArrayInputStream(maskedFrame(0x1, text.toByteArray())))
        assertTrue(f is WsCodec.WsFrame.Text)
        assertEquals(text, (f as WsCodec.WsFrame.Text).text)
    }

    @Test fun closeFrameRoundTrip() {
        val f = WsCodec.readFrame(ByteArrayInputStream(maskedFrame(0x8, ByteArray(0))))
        assertSame(WsCodec.WsFrame.Close, f)
    }

    @Test fun pingFrameRoundTrip() {
        val f = WsCodec.readFrame(ByteArrayInputStream(maskedFrame(0x9, "p".toByteArray())))
        assertTrue(f is WsCodec.WsFrame.Ping)
        assertArrayEquals("p".toByteArray(), (f as WsCodec.WsFrame.Ping).payload)
    }

    @Test fun encodeTextProducesUnmaskedServerFrame() {
        val enc = WsCodec.encodeText("hi")
        assertEquals(0x81, enc[0].toInt() and 0xFF)   // FIN + text opcode
        assertEquals(2, enc[1].toInt() and 0xFF)      // length, mask bit clear
        assertArrayEquals("hi".toByteArray(), enc.copyOfRange(2, 4))
    }

    @Test fun oversizedPayloadRejectedAsClose() {
        // declare a 70 KB payload in the 64-bit extended length form without sending it: must come back as Close
        val head = byteArrayOf(0x81.toByte(), (0x80 or 127).toByte()) + byteArrayOf(0, 0, 0, 0, 0, 1, 0x18, 0x6A) + ByteArray(4)
        val f = WsCodec.readFrame(ByteArrayInputStream(head))
        assertSame(WsCodec.WsFrame.Close, f)
    }

    // ---------------------------------------------------------------- PcContract

    @Test fun clampBoundaries() {
        val c = PcContract.clamp(NedVel(2f, 2f, -0.9f, 100f))
        assertEquals(1.0f, c.vn, 1e-6f)
        assertEquals(1.0f, c.ve, 1e-6f)
        assertEquals(-0.5f, c.vd, 1e-6f)
        assertEquals(30f, c.yawRate, 1e-6f)
        val inside = NedVel(0.25f, -0.5f, 0.1f, -12f)
        assertEquals(inside, PcContract.clamp(inside))   // inside values unchanged
    }

    @Test fun djiFieldMappingGroundVelocity() {
        // Ground | Velocity table row: roll -> north, pitch -> east, throttle positive = UP (so -vd), yaw = deg/s clockwise
        assertArrayEquals(floatArrayOf(0.5f, -0.25f, 15f, -0.3f), PcContract.toDjiFields(NedVel(0.5f, -0.25f, 0.3f, 15f)), 1e-6f)
    }

    @Test fun gpsLevelScale() {
        assertEquals(0, PcContract.gpsLevel(3))
        assertEquals(1, PcContract.gpsLevel(5))
        assertEquals(2, PcContract.gpsLevel(8))
        assertEquals(3, PcContract.gpsLevel(12))
    }

    // ---------------------------------------------------------------- PcWatchdog

    @Test fun watchdogReleaseThenLand() {
        var now = 0L
        val w = PcWatchdog { now }
        w.onMessage(0); w.setEngaged(true)
        assertEquals(PcEvent.NONE, w.step(999))
        assertEquals(PcEvent.RELEASE, w.step(1001))          // silent > WATCHDOG_MS
        assertEquals(PcEvent.NONE, w.step(1500))             // RELEASE fires once per silence period
        assertEquals(PcEvent.LAND, w.step(11002))            // > LAND_AFTER_MS after the release, still silent
        assertEquals(PcEvent.NONE, w.step(60000))            // LAND fires once
    }

    @Test fun messageBeforeLandDeadlineCancelsLandAndReleaseRefires() {
        var now = 0L
        val w = PcWatchdog { now }
        w.onMessage(0); w.setEngaged(true)
        assertEquals(PcEvent.RELEASE, w.step(1001))
        w.onMessage(5000)                                    // PC returns before the 10 s -> no LAND
        assertEquals(PcEvent.NONE, w.step(6000))
        // a stale LAND from the first silence period can never fire; a NEW silence just re-fires RELEASE
        assertEquals(PcEvent.RELEASE, w.step(99999))
    }

    @Test fun releaseRefiresAfterFreshSilence() {
        var now = 0L
        val w = PcWatchdog { now }
        w.onMessage(0); w.setEngaged(true)
        now = 1001; assertEquals(PcEvent.RELEASE, w.step(1001))
        w.onMessage(5000)                                    // cancels pending LAND
        now = 6000; assertEquals(PcEvent.NONE, w.step(6000)) // only 1000 ms: not > 1000
        now = 6001; assertEquals(PcEvent.RELEASE, w.step(6001))  // fresh RELEASE after another 1 s of silence
    }

    @Test fun clientGoneArmsLandCountdown() {
        var now = 0L
        val w = PcWatchdog { now }
        w.onMessage(0); w.setEngaged(true)
        now = 500
        assertTrue(w.onClientGone(500))                      // engaged -> release now
        assertEquals(PcEvent.NONE, w.step(501))
        assertEquals(PcEvent.LAND, w.step(10501))            // 10 s after the disconnect release
        assertFalse(w.onClientGone(10600))                   // not engaged anymore: no second release
    }
}
