package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** Diag.printable: native tombstone protos become readable lines; text traces pass through unchanged. */
class DiagTest {
    @Test fun textTracePassesThrough() {
        val t = "java.lang.RuntimeException: boom\n\tat com.ryan.dronerelay.MainActivity.onCreate(MainActivity.kt:53)"
        assertEquals(t, Diag.printable(t.toByteArray()))
    }

    @Test fun binaryTombstoneKeepsReadableRuns() {
        val junk = byteArrayOf(0x0a, 0x12, -0x3f, -0x01, 0x00, 0x7f, -0x80, 0x03)
        val b = junk + "SIGSEGV".toByteArray() + junk + "libdjisdk.so".toByteArray() + junk + "ab".toByteArray() + junk
        val out = Diag.printable(b)
        assertEquals("SIGSEGV\nlibdjisdk.so", out)          // short runs ("ab") and control bytes dropped
        assertFalse(out.any { it.code < 0x20 && it != '\n' })
    }
}
