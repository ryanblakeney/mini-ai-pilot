package com.ryan.dronerelay.pilot.sim

import java.io.DataInputStream
import java.io.EOFException
import java.io.IOException

/**
 * The SimLink wire framing (same as the phone app's SimLink.kt, TCP, both directions):
 *
 *     [type: 1 byte ASCII]['length': 4 bytes BIG-endian][payload]
 *
 * types: 'T' telemetry JSON (bridge->client), 'F' JPEG frame (unused here),
 * 'V' {"fwd","right","down","yaw"} body-frame velocity (client->bridge),
 * 'C' {"cmd":"enable|disable|takeoff|land|home|cancel_home"} (client->bridge).
 */
object SimCodec {
    /** Same ceiling as the phone client (frames this big are attacks or bugs, never telemetry). */
    const val MAX_FRAME_LEN = 8_000_000

    fun frame(type: Char, payload: ByteArray): ByteArray {
        val out = ByteArray(5 + payload.size)
        out[0] = type.code.toByte()
        out[1] = ((payload.size ushr 24) and 0xFF).toByte()
        out[2] = ((payload.size ushr 16) and 0xFF).toByte()
        out[3] = ((payload.size ushr 8) and 0xFF).toByte()
        out[4] = (payload.size and 0xFF).toByte()
        payload.copyInto(out, 5)
        return out
    }

    /**
     * Read one frame. Returns null ONLY on a clean EOF before the first byte (peer closed
     * between frames); throws on EOF mid-frame or a bogus declared length.
     */
    fun readFrame(input: DataInputStream): Pair<Char, ByteArray>? {
        val first = input.read()
        if (first < 0) return null
        val type = first.toChar()
        val len = input.readInt()                    // EOFException on a partial header
        if (len < 0 || len > MAX_FRAME_LEN) throw IOException("bad SimLink frame length $len")
        val buf = ByteArray(len)
        input.readFully(buf)                        // throws EOFException if the peer dies mid-payload
        return Pair(type, buf)
    }

    // ---- WEAVE-2R D-2: 'C' capture verb (opt-in; the DEFAULT path never touches these) ----
    /** 'C' command-frame payload asking the bridge to serve its cached SCENE jpeg.
     *  The request rides the EXISTING 'C' command channel — the frame type itself is not new;
     *  only the "capture" verb is. With no request sent, wire traffic is byte-identical. */
    fun captureRequestFrame(): ByteArray = frame('C', captureRequestJson)

    /** The exact request JSON (exposed so tests pin the verb without a socket). */
    val captureRequestJson: ByteArray
        get() = "{\"cmd\":\"capture\"}".toByteArray()

    /**
     * Parse a bridge 'C' capture REPLY payload {t_ms, jpeg_b64} (design D-2). Returns
     * (bridge t_ms, decoded jpeg bytes) or null for an error/unknown reply (never throws:
     * a capture reply arriving on a non-capture run must not kill the reader thread).
     */
    fun parseCaptureReply(payload: ByteArray): Pair<Long, ByteArray>? = try {
        val j = org.json.JSONObject(String(payload))
        val b64 = j.optString("jpeg_b64", "")
        if (b64.isEmpty()) null
        else Pair(j.optLong("t_ms", -1L), java.util.Base64.getDecoder().decode(b64))
    } catch (e: Exception) {
        null
    }
}
