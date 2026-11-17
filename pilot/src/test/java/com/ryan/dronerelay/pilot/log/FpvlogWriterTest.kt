package com.ryan.dronerelay.pilot.log

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class FpvlogWriterTest {
    private fun tmp(): File = File.createTempFile("fpvlog", ".jsonl").apply { deleteOnExit() }
    private fun lines(f: File) = f.readLines().filter { it.isNotBlank() }.map { JSONObject(it) }

    @Test fun headerIsFirstLineAndMatchesSpec() {
        val f = tmp()
        FpvlogWriter(f.path, "step0 run", 1794718332.5).close()
        val recs = lines(f)
        assertEquals(1, recs.size)
        val h = recs[0]
        assertEquals("hdr", h.getString("rec"))
        assertEquals(1, h.getInt("v"))
        assertEquals("step0 run", h.getString("name"))
        assertEquals(1794718332.5, h.getDouble("t0"), 1e-6)
        assertEquals("NED", h.getString("world"))
        assertEquals(0.25, h.getDouble("cell"), 1e-9)
        assertTrue("cam omitted when none", !h.has("cam"))
    }

    @Test fun headerKeepsOptionalCam() {
        val f = tmp()
        FpvlogWriter(f.path, "with cam", 1.0, cam = JSONObject().put("w", 1280).put("h", 720)
            .put("fx", 853.951).put("fy", 853.951).put("cx", 640.0).put("cy", 360.0)).close()
        val cam = lines(f)[0].getJSONObject("cam")
        assertEquals(1280, cam.getInt("w"))
        assertEquals(853.951, cam.getDouble("fx"), 1e-9)
    }

    @Test fun framePoseShapesAndAscendingT() {
        val f = tmp()
        val w = FpvlogWriter(f.path, "r", 100.0)
        w.frame(0.0, doubleArrayOf(-1.0, 2.0, -5.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0))
        w.frame(0.2, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(0.7, 0.0, 0.0, 0.7),
            tgt = doubleArrayOf(1.0, 1.0, -5.0), tag = "leg 0")
        w.frame(0.2, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0))  // tie -> bumped
        w.close()
        val recs = lines(f)
        assertEquals(4, recs.size)   // hdr + 3 frames
        val f1 = recs[1]
        assertEquals("f", f1.getString("rec"))
        assertEquals(0, f1.getInt("seq"))
        val p = f1.getJSONObject("pose").getJSONArray("p")
        val q = f1.getJSONObject("pose").getJSONArray("q")
        assertEquals(3, p.length())
        assertEquals(4, q.length())
        val ts = recs.drop(1).map { it.getDouble("t") }
        assertTrue("t strictly ascending: $ts", ts.zipWithNext().all { (a, b) -> b > a })
        assertEquals(3, recs[2].getJSONArray("tgt").length())
        assertEquals("leg 0", recs[2].getString("tag"))
    }

    @Test fun seqStrictlyAscendingFromZero() {
        val f = tmp()
        val w = FpvlogWriter(f.path, "r", 0.0)
        for (i in 0 until 5) w.frame(i * 0.1, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0))
        w.close()
        val seqs = lines(f).drop(1).map { it.getInt("seq") }
        assertEquals(listOf(0, 1, 2, 3, 4), seqs)
    }

    @Test fun tagEscapingOfQuotesAndBackslashes() {
        val f = tmp()
        val nasty = "he said \"hi\" c:\\fpv\\ops end"
        val w = FpvlogWriter(f.path, "r", 0.0)
        w.frame(0.0, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0), tag = nasty)
        w.close()
        val raw = f.readLines()[1]
        assertTrue("raw line carries escapes", raw.contains("\\\"") && raw.contains("\\\\"))
        val recs = lines(f)
        assertEquals(nasty, recs[1].getString("tag"))
    }

    @Test fun poseArityEnforced() {
        val f = tmp()
        val w = FpvlogWriter(f.path, "r", 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            w.frame(0.0, doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            w.frame(0.0, doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(1.0, 0.0, 0.0))
        }
        w.close()
    }

    private fun <T> assertThrows(expected: Class<T>, block: () -> Unit) {
        try { block(); throw AssertionError("expected ${expected.simpleName}") }
        catch (e: Throwable) { if (!expected.isInstance(e)) throw AssertionError("expected ${expected.simpleName}, got $e") }
    }
}
