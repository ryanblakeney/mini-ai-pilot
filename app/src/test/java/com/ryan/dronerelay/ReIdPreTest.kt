package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** ReIdPre preprocessing: crop + normalization must match the export recipe. */
class ReIdPreTest {
    @Test fun cropPreprocessingMatchesTheTrainingRecipe() {
        val w = 64; val h = 48
        val f = RgbFrame(w, h, IntArray(w * h) { (0xFF shl 24) or (200 shl 16) or (100 shl 8) or 50 }, 0)
        val x = ReIdPre.cropChw(f, Det(0, 1f, 0.2f, 0.1f, 0.6f, 0.9f))!!
        assertEquals(3 * ReIdPre.W * ReIdPre.H, x.size)
        val plane = ReIdPre.W * ReIdPre.H
        assertEquals((200 / 255f - 0.485f) / 0.229f, x[plane / 2], 1e-4f)                // R plane first
        assertEquals((100 / 255f - 0.456f) / 0.224f, x[plane + plane / 2], 1e-4f)
        assertEquals((50 / 255f - 0.406f) / 0.225f, x[2 * plane + plane / 2], 1e-4f)
        assertNull(ReIdPre.cropChw(f, Det(0, 1f, 0.5f, 0.5f, 0.52f, 0.6f)))              // too small to fingerprint
    }
}
