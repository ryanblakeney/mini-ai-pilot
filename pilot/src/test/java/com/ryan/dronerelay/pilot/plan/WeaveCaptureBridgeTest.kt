package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.plan3d.parsePoseTrue
import com.ryan.dronerelay.pilot.sim.SimCodec
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * WEAVE-2R D-2 (t_17c7e9ca) protocol-side tests, JVM mirror of design D-2's T6 gate:
 * the P-frame quat extension is purely ADDITIVE (a payload without w/x/y/z parses exactly as
 * before with quat == null), and the 'C' capture verb round-trips through SimCodec without
 * ever touching the default path (which never sends it).
 */
class WeaveCaptureBridgeTest {
    private val basePayload = """{"true":{"n":1.5,"e":-2.25,"alt":-3.125,"vn":0,"ve":0,"vd":0,"yaw_deg":45.0,"ticks":12345}}"""
    private val quatPayload = """{"true":{"n":1.5,"e":-2.25,"alt":-3.125,"vn":0,"ve":0,"vd":0,"yaw_deg":45.0,"ticks":12345,"w":0.9238795,"x":0.0,"y":0.0,"z":0.3826834}}"""

    @Test fun t6a_poseTrue_withoutQuatFields_parsesExactlyAsBefore_quatNull() {
        val p = parsePoseTrue(basePayload, 999L)
        assertEquals(1.5f, p.north, 0f); assertEquals(-2.25f, p.east, 0f)
        assertEquals(3.125f, p.down, 0f); assertEquals(45.0f, p.yawDeg, 0f)
        assertEquals(999L, p.tMs)
        assertNull("no w/x/y/z keys => quat stays null (base wire shape)", p.quat)
    }

    @Test fun t6b_poseTrue_withQuatFields_readsAllFour() {
        val p = parsePoseTrue(quatPayload, 999L)
        // same base fields as before — the quat is additive, nothing else moved
        assertEquals(1.5f, p.north, 0f); assertEquals(45.0f, p.yawDeg, 0f)
        assertNotNull(p.quat)
        assertArrayEquals(doubleArrayOf(0.9238795, 0.0, 0.0, 0.3826834), p.quat!!, 1e-9)
    }

    @Test fun t6c_captureRequest_isTheExactVerb_onTheExistingCChannel() {
        assertEquals("{\"cmd\":\"capture\"}", String(SimCodec.captureRequestJson))
        val f = SimCodec.captureRequestFrame()
        assertEquals('C'.code, f[0].toInt() and 0xFF)   // frame type 'C' already existed; only the verb is new
        val len = ((f[1].toInt() and 0xFF) shl 24) or ((f[2].toInt() and 0xFF) shl 16) or
            ((f[3].toInt() and 0xFF) shl 8) or (f[4].toInt() and 0xFF)
        assertEquals(17, len)
        assertEquals("{\"cmd\":\"capture\"}", String(f, 5, len))
    }

    @Test fun t6d_captureReply_parsesAndDecodes_jpeg() {
        val jpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0x01, 0x02, 0xFF.toByte(), 0xD9.toByte())
        val b64 = java.util.Base64.getEncoder().encodeToString(jpeg)
        val reply = SimCodec.parseCaptureReply("""{"t_ms":4242,"jpeg_b64":"$b64"}""".toByteArray())
        assertNotNull(reply)
        assertEquals(4242L, reply!!.first)
        assertArrayEquals(jpeg, reply.second)
    }

    @Test fun t6e_captureReply_errorOrGarbage_returnsNull_neverThrows() {
        assertNull(SimCodec.parseCaptureReply("""{"t_ms":1,"error":"no scene jpeg yet"}""".toByteArray()))
        assertNull(SimCodec.parseCaptureReply("not json".toByteArray()))
        assertNull(SimCodec.parseCaptureReply(ByteArray(0)))
    }
}
