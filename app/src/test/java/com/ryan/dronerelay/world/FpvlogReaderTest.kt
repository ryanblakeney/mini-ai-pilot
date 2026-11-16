package com.ryan.dronerelay.world

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/** Resolves the bundled replay fixture from wherever Gradle runs the JVM tests (app/ or repo root). */
internal fun fpvlogFixtureFile(): File {
    val candidates = listOf(
        File("src/main/assets/world_replay_sample.fpvlog.jsonl"),
        File("app/src/main/assets/world_replay_sample.fpvlog.jsonl")
    )
    return candidates.firstOrNull { it.isFile }
        ?: throw AssertionError("fixture not found; cwd=${File(".").absoluteFile}")
}

internal fun readAllFrames(file: File = fpvlogFixtureFile()): List<WorldSnapshot> {
    val frames = mutableListOf<WorldSnapshot>()
    FpvlogReader.read(file) { frames.add(it) }
    return frames
}

class FpvlogReaderTest {

    @Test fun headerAndFramesStream() {
        val frames = mutableListOf<WorldSnapshot>()
        val hdr = FpvlogReader.read(fpvlogFixtureFile()) { frames.add(it) }
        assertNotNull("header must parse", hdr)
        assertEquals(1, hdr!!.v)
        assertEquals("NED", hdr.world)
        assertEquals(0.2, hdr.cell, 1e-12)
        assertNotNull("cam block present in fixture header", hdr.cam)
        assertEquals(1280, hdr.cam!!.optInt("w"))
        assertTrue(">= 30 frame lines, got ${frames.size}", frames.size >= 30)
        // seq strictly ascending, tMs ascending after the required-strict t rule
        assertTrue(frames.zipWithNext().all { (a, b) -> b.seq > a.seq && b.tMs >= a.tMs })
        assertEquals(0.0, frames.first().tMs.toDouble(), 0.5)
    }

    @Test fun voxelCenterFormulaMatchesSpec() {
        // independent parse of the raw first frame line, then compare against the reader + formula
        val raw = fpvlogFixtureFile().readText().lineSequence().elementAt(1)
        val o = JSONObject(raw)
        val vox = o.getJSONObject("vox")
        val cell = vox.getDouble("cell")
        val origin = vox.getJSONArray("o")
        val idx = vox.getJSONArray("i").getJSONArray(0)
        val expected = DoubleArray(3) { (idx.getDouble(it) + 0.5) * cell + origin.getDouble(it) }

        val snap = readAllFrames().first()
        val actual = voxelCenter(
            snap.voxels.occ[0], snap.voxels.occ[1], snap.voxels.occ[2],
            snap.voxels.cell, snap.voxels.origin
        )
        for (i in 0 until 3) assertEquals(expected[i], actual[i], 1e-9)
    }

    @Test fun unknownKeysAndUnknownRecsAreIgnored() {
        val tmp = File.createTempFile("fpvlogtolerance", ".jsonl")
        try {
            tmp.writeText(
                """
                {"rec":"hdr","v":1,"cell":0.2,"brand_new_header_key":{"a":1}}
                {"rec":"telemetry_drop","whatever":[1,2,3]}
                this line is not json at all
                {"rec":"f","seq":7,"t":0.5,"future":"x","pose":{"p":[1,2,3],"q":[1,0,0,0],"inside_pose_unknown":9},"vox":{"o":[0,0,0],"cell":0.2,"i":[[4,5,6]],"newvoxkey":true},"tgt":[9,9,9],"tag":"t","extra":{"deep":[1]}}
                """.trimIndent() + "\n"
            )
            val frames = mutableListOf<WorldSnapshot>()
            val hdr = FpvlogReader.read(tmp) { frames.add(it) }
            assertNotNull(hdr)
            assertEquals(0.2, hdr!!.cell, 1e-12)
            assertEquals(1, frames.size)
            val f = frames[0]
            assertEquals(7, f.seq)
            assertEquals(500L, f.tMs)
            assertArrayEq(doubleArrayOf(1.0, 2.0, 3.0), f.pose.pos)
            assertArrayEq(doubleArrayOf(9.0, 9.0, 9.0), f.tgt!!)
            assertEquals(3, f.voxels.occ.size)
            assertEquals("t", f.tag)
            assertNull(f.paths)
        } finally { tmp.delete() }
    }

    @Test fun pathsAndTargetOnLastFrames() {
        val frames = readAllFrames()
        val tail = frames.takeLast(3)
        for (f in tail) {
            val p = f.paths
            assertNotNull("synthetic tail frames must carry paths (seq ${f.seq})", p)
            assertEquals("candidate fan of 6", 6, p!!.candidates.size)
            assertTrue(p.candidates.all { it.size >= 2 })
            assertNotNull("chosen path", p.chosen)
            assertNotNull("backup path", p.backup)
            assertNotNull("tgt ahead of drone", f.tgt)
            assertTrue("tag notes the synthesis", f.tag!!.contains("synthetic"))
            assertTrue("unknown frontier present", f.voxels.unknown.isNotEmpty())
            assertTrue("u count capped at 1500", f.voxels.unknown.size / 3 <= 1500)
        }
        // copied frames before the synthetic tail carry no paths block (planner not wired in the source log)
        assertTrue(frames.take(frames.size - 3).all { it.paths == null })
    }

    private fun assertArrayEq(expected: DoubleArray, actual: DoubleArray) {
        assertEquals(expected.size, actual.size)
        for (i in expected.indices) assertEquals(expected[i], actual[i], 1e-9)
    }
}
