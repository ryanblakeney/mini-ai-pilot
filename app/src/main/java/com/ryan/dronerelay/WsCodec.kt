package com.ryan.dronerelay

import java.io.EOFException
import java.io.InputStream
import java.security.MessageDigest
import java.util.Base64

/**
 * Dependency-free server-side subset of RFC 6455 (the WebSocket protocol), pure Kotlin so it is JVM-testable.
 * Enough for the PC control link: the handshake accept-key hash, unmasked text frames out, and a reader for the
 * masked text / close / ping / pong frames a browser or websocat sends in. minSdk is 26 so java.util.Base64 is fine.
 */
object WsCodec {
    /** The RFC 6455 magic GUID concatenated with the client key before hashing. */
    const val GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
    /** Payloads larger than this are rejected (defensive against a broken or hostile client). */
    const val MAX_PAYLOAD = 64 * 1024

    /** SHA-1(secKey + GUID), base64 — the value for the Sec-WebSocket-Accept response header. */
    fun acceptKey(secWebSocketKey: String): String =
        Base64.getEncoder().encodeToString(
            MessageDigest.getInstance("SHA-1").digest((secWebSocketKey + GUID).toByteArray(Charsets.US_ASCII))
        )

    /** Build one frame: FIN + opcode + payload (7 / 16 / 64-bit length forms), never masked (masking is client->server only). */
    private fun frame(opcode: Int, payload: ByteArray): ByteArray {
        val len = payload.size
        val out = java.io.ByteArrayOutputStream(len + 10)
        out.write((0x80 or opcode))
        when {
            len <= 125 -> out.write(len)
            len <= 0xFFFF -> { out.write(126); out.write((len ushr 8) and 0xFF); out.write(len and 0xFF) }
            else -> {
                out.write(127)
                val l = len.toLong()
                for (i in 7 downTo 0) out.write(((l ushr (8 * i)) and 0xFF).toInt())
            }
        }
        out.write(payload)
        return out.toByteArray()
    }

    /** An unmasked FIN+opcode-1 text frame (server -> client). */
    fun encodeText(s: String): ByteArray = frame(0x1, s.toByteArray(Charsets.UTF_8))
    /** A close frame (no payload). */
    fun encodeClose(): ByteArray = frame(0x8, ByteArray(0))
    /** A pong frame answering a ping. */
    fun encodePong(payload: ByteArray): ByteArray = frame(0xA, payload)

    /** One decoded client->server frame. */
    sealed class WsFrame {
        data class Text(val text: String) : WsFrame()
        object Close : WsFrame()
        data class Ping(val payload: ByteArray) : WsFrame() {
            override fun equals(other: Any?) = other is Ping && payload.contentEquals(other.payload)
            override fun hashCode() = payload.contentHashCode()
        }
        data class Pong(val payload: ByteArray) : WsFrame() {
            override fun equals(other: Any?) = other is Pong && payload.contentEquals(other.payload)
            override fun hashCode() = payload.contentHashCode()
        }
    }

    private fun readFully(inp: InputStream, n: Int): ByteArray {
        val b = ByteArray(n)
        var got = 0
        while (got < n) {
            val r = inp.read(b, got, n - got)
            if (r < 0) throw EOFException("socket closed mid-frame")
            got += r
        }
        return b
    }

    private fun readLong(inp: InputStream, n: Int): Long {
        var v = 0L
        repeat(n) { v = (v shl 8) or (inp.read().toLong() and 0xFF) }
        return v
    }

    /**
     * Read one client->server frame: handles 7/16/64-bit lengths and XOR-unmasks the payload.
     * Returns null on a clean end of stream BEFORE any frame bytes; throws EOF on a truncated frame.
     * Payloads over [MAX_PAYLOAD] (or negative/absurd lengths) come back as [WsFrame.Close] (reject + hang up).
     */
    fun readFrame(input: InputStream): WsFrame? {
        val b0 = input.read(); if (b0 < 0) return null
        val b1 = input.read(); if (b1 < 0) throw EOFException("frame head truncated")
        val opcode = b0 and 0x0F
        val masked = (b1 and 0x80) != 0
        val declared = b1 and 0x7F
        val len = when (declared) {
            126 -> readLong(input, 2)
            127 -> readLong(input, 8)
            else -> declared.toLong()
        }
        if (len < 0 || len > MAX_PAYLOAD) return WsFrame.Close
        val mask = if (masked) readFully(input, 4) else ByteArray(4)
        val payload = readFully(input, len.toInt())
        if (masked) for (i in payload.indices) payload[i] = (payload[i].toInt() xor mask[i % 4].toInt()).toByte()
        return when (opcode) {
            0x1 -> WsFrame.Text(String(payload, Charsets.UTF_8))
            0x8 -> WsFrame.Close
            0x9 -> WsFrame.Ping(payload)
            0xA -> WsFrame.Pong(payload)
            else -> WsFrame.Close // unknown/unsupported opcode: hang up politely
        }
    }
}
