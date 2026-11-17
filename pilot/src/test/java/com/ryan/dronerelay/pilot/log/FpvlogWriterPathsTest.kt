package com.ryan.dronerelay.pilot.log

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/**
 * The `paths` frame overload (frozen fpvlog/1: "paths":{"c":[...],"ch":[...],"bk":[...]}).
 * The file lands under the project build dir; the worker step validates it with
 * viz/validate_fpvlog.py (no python inside gradle, per the decisions doc).
 */
class FpvlogWriterPathsTest {
    private fun tmpFile(name: String): File {
        val dir = File("build/tmp")
        dir.mkdirs()
        return File(dir, name).also { if (it.exists()) it.delete() }
    }

    private fun poly(base: Double, n: Int = 6) = (0 until n).map { i -> doubleArrayOf(base + i * 0.5, base, -1.0) }

    private fun lines(f: File) = f.readLines().filter { it.isNotBlank() }.map { JSONObject(it) }

    @Test fun pathsRecordShapesAndOmissionOfEmptyKeys() {
        val f = tmpFile("paths_test.fpvlog.jsonl")
        val cam = JSONObject().put("w", 1280).put("h", 720).put("fx", 853.951)
            .put("fy", 853.951).put("cx", 640.0).put("cy", 360.0)
        val w = FpvlogWriter(f.path, "paths run", 1794718332.0, cam = cam)
        w.frame(0.0, doubleArrayOf(0.0, 0.0, -1.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0),
            doubleArrayOf(5.0, 0.0, -1.0), "cruise",
            chosen = poly(0.0), backup = poly(2.0), candidates = (0 until 8).map { poly(it * 1.0) })
        w.frame(0.2, doubleArrayOf(1.0, 0.0, -1.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0),
            null, "chosen only", chosen = poly(0.0), backup = null, candidates = emptyList())
        w.frame(0.4, doubleArrayOf(2.0, 0.0, -1.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0),
            null, "no planner", chosen = null, backup = null, candidates = null)
        w.close()

        val recs = lines(f)
        assertEquals("hdr + 3 frames", 4, recs.size)
        assertEquals("cam kept in header", 1280, recs[0].getJSONObject("cam").getInt("w"))

        val paths = recs[1].getJSONObject("paths")
        val c = paths.getJSONArray("c")
        assertTrue("c <= 8 candidates", c.length() <= 8)
        assertEquals(8, c.length())
        for (i in 0 until c.length()) assertPolyline(c.getJSONArray(i))
        assertPolyline(paths.getJSONArray("ch"))
        assertPolyline(paths.getJSONArray("bk"))

        val p1 = recs[2].getJSONObject("paths")
        assertFalse("empty candidates list -> c key omitted", p1.has("c"))
        assertTrue(p1.has("ch"))
        assertFalse("null backup -> bk key omitted", p1.has("bk"))

        assertFalse("all-null paths -> whole record omitted", recs[3].has("paths"))
    }

    @Test fun capsEnforcedByRequire() {
        val w = FpvlogWriter(tmpFile("paths_caps.fpvlog.jsonl").path, "caps", 0.0)
        val p = doubleArrayOf(0.0, 0.0, 0.0)
        val q = doubleArrayOf(1.0, 0.0, 0.0, 0.0)
        try {
            assertThrows(IllegalArgumentException::class.java) {
                w.frame(0.0, p, q, null, null, (0 until 33).map { doubleArrayOf(0.0, 0.0, 0.0) }, null, null)
            }
            assertThrows(IllegalArgumentException::class.java) {
                w.frame(0.0, p, q, null, null, null, List(33) { doubleArrayOf(0.0, 0.0, 0.0) }, null)
            }
            assertThrows(IllegalArgumentException::class.java) {
                w.frame(0.0, p, q, null, null, null, null, (0 until 9).map { poly(0.0) })
            }
        } finally {
            w.close()
        }
    }

    private fun assertPolyline(poly: JSONArray) {
        assertTrue("polyline <= 32 pts", poly.length() <= 32)
        assertTrue("polyline >= 2 pts (validator floor)", poly.length() >= 2)
        for (i in 0 until poly.length()) {
            val pt = poly.getJSONArray(i)
            assertEquals("path point is an [n,e,d] triple", 3, pt.length())
        }
    }

    private fun <T> assertThrows(expected: Class<T>, block: () -> Unit) {
        try { block(); throw AssertionError("expected ${expected.simpleName}") } catch (e: Throwable) {
            if (!expected.isInstance(e)) throw AssertionError("expected ${expected.simpleName}, got $e")
        }
    }
}
