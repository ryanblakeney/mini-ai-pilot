package com.ryan.dronerelay.world

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class WorldSceneTest {

    private fun snap(seq: Int, x: Double, occN: Int, uN: Int, paths: Paths? = null, tgt: DoubleArray? = null): WorldSnapshot {
        val occ = IntArray(occN * 3)
        for (i in 0 until occN) { occ[i * 3] = i % 100; occ[i * 3 + 1] = (i / 100) % 100; occ[i * 3 + 2] = i / 500 }
        val u = IntArray(uN * 3)
        for (i in 0 until uN) { u[i * 3] = 200 + i % 100; u[i * 3 + 1] = 0; u[i * 3 + 2] = 0 }
        return WorldSnapshot(
            seq, seq * 100L,
            Pose(doubleArrayOf(x, 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0)),
            Voxels(occ, IntArray(0), u, doubleArrayOf(0.0, 0.0, 0.0), 0.2),
            paths, tgt, null
        )
    }

    @Test fun cubeCountIsOccOrCap() {
        val scene = WorldScene()
        for (f in readAllFrames()) {
            val occN = f.voxels.occ.size / 3
            assertEquals("seq ${f.seq}", minOf(occN, WorldScene.MAX_CUBES), scene.build(f).cubes.count)
        }
        // synthetic oversize frame: 5000 occ -> exactly 4000 uniform subsampled
        assertEquals(WorldScene.MAX_CUBES, WorldScene().build(snap(0, 0.0, 5000, 0)).cubes.count)
    }

    @Test fun unknownWireframesCapped() {
        assertEquals(1500, WorldScene().build(snap(0, 0.0, 10, 2000)).unknownBoxes.count)
        assertEquals(7, WorldScene().build(snap(0, 0.0, 10, 7)).unknownBoxes.count)
        // fixture tail carries the synthetic frontier: capped at 1500, grey wireframe colour
        val tail = WorldScene().build(readAllFrames().last())
        assertEquals(1500, tail.unknownBoxes.count)
        assertEquals(VizColors.UNKNOWN, tail.unknownBoxes.colorArgb)
    }

    @Test fun rampColorsStayWithinPaletteRange() {
        var rMin = 255; var rMax = 0; var gMin = 255; var gMax = 0; var bMin = 255; var bMax = 0
        for (stop in VizColors.RAMP_RGB) {
            rMin = minOf(rMin, (stop[0] * 255).toInt()); rMax = maxOf(rMax, (stop[0] * 255).toInt())
            gMin = minOf(gMin, (stop[1] * 255).toInt()); gMax = maxOf(gMax, (stop[1] * 255).toInt())
            bMin = minOf(bMin, (stop[2] * 255).toInt()); bMax = maxOf(bMax, (stop[2] * 255).toInt())
        }
        val scene = WorldScene()
        for (f in readAllFrames()) {
            val cubes = scene.build(f).cubes
            for (c in cubes.colors) {
                assertEquals("opaque", 0xFF, (c ushr 24) and 0xFF)
                val r = (c ushr 16) and 0xFF; val g = (c ushr 8) and 0xFF; val b = c and 0xFF
                assertTrue("r=$r outside [$rMin,$rMax]", r in (rMin - 1)..(rMax + 1))
                assertTrue("g=$g outside [$gMin,$gMax]", g in (gMin - 1)..(gMax + 1))
                assertTrue("b=$b outside [$bMin,$bMax]", b in (bMin - 1)..(bMax + 1))
            }
        }
    }

    @Test fun colourWindowWidensOnlyAndResets() {
        fun snapZ(seq: Int, zLo: Int, zHi: Int): WorldSnapshot {
            val occ = intArrayOf(0, 0, zLo, 0, 1, zHi)
            return WorldSnapshot(
                seq, seq * 100L,
                Pose(doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0)),
                Voxels(occ, IntArray(0), IntArray(0), doubleArrayOf(0.0, 0.0, 0.0), 0.2),
                null, null, null
            )
        }
        val scene = WorldScene()
        val seed = scene.build(snapZ(0, -20, 10))
        assertEquals((-20 + 0.5) * 0.2, seed.zMin, 1e-9)
        assertEquals((10 + 0.5) * 0.2, seed.zMax, 1e-9)
        val narrow = scene.build(snapZ(1, -5, 0))              // fully inside the old window
        assertEquals("never shrinks", seed.zMin, narrow.zMin, 1e-9)
        assertEquals("never shrinks", seed.zMax, narrow.zMax, 1e-9)
        val wider = scene.build(snapZ(2, -30, 25))             // widening is immediate
        assertEquals((-30 + 0.5) * 0.2, wider.zMin, 1e-9)
        assertEquals((25 + 0.5) * 0.2, wider.zMax, 1e-9)
        scene.resetColorWindow()                               // view/feed restart reseeds
        val fresh = scene.build(snapZ(3, -5, 0))
        assertEquals((-5 + 0.5) * 0.2, fresh.zMin, 1e-9)
        assertEquals((0 + 0.5) * 0.2, fresh.zMax, 1e-9)
    }

    @Test fun trailGrowsToCap() {
        val scene = WorldScene()
        for (i in 0 until 80) {
            val frame = scene.build(snap(i, i.toDouble(), 3, 0))
            assertEquals("after build ${i + 1}", minOf(i + 1, WorldScene.MAX_TRAIL), frame.trail.count)
        }
        val last = scene.build(snap(80, 80.0, 3, 0))
        assertEquals(WorldScene.MAX_TRAIL, last.trail.count)
        assertEquals(1f, last.trail.fade.last(), 0f)   // head is white-side
        assertEquals(0f, last.trail.fade.first(), 0f)  // tail fades out
    }

    @Test fun allThreePathKindsBatched() {
        val frame = WorldScene().build(readAllFrames().last())
        val kinds = frame.paths.map { it.kind }.toSet()
        assertTrue("got $kinds", kinds == setOf(PathKind.Candidate, PathKind.Chosen, PathKind.Backup))
        val cand = frame.paths.first { it.kind == PathKind.Candidate }
        assertEquals(6, cand.polylines.size)
        assertTrue(cand.polylines.all { it.size / 3 in 2..WorldScene.MAX_PATH_POINTS })
        assertEquals(VizColors.PATH_CHOSEN, frame.paths.first { it.kind == PathKind.Chosen }.colorArgb)
        assertEquals(VizColors.PATH_BACKUP, frame.paths.first { it.kind == PathKind.Backup }.colorArgb)
        assertNotNull("target marker batched", frame.targetPos)
        // path-point cap: a 100-point chosen path must come back clipped to 32
        val big = snap(0, 0.0, 0, 0, Paths(emptyList(), (0 until 100).map { doubleArrayOf(it.toDouble(), 0.0, 0.0) }, null))
        assertEquals(WorldScene.MAX_PATH_POINTS, WorldScene().build(big).paths.first { it.kind == PathKind.Chosen }.polylines.single().size / 3)
    }

    @Test fun medianSceneBuildTimePrinted() {
        val frames = readAllFrames()
        val warm = WorldScene()
        frames.forEach { warm.build(it) }           // warm up JIT before measuring
        val scene = WorldScene()
        val times = frames.map { scene.buildTimed(it).second }
        val medianMs = times.sorted()[times.size / 2] / 1e6
        println("[world] scene build median over ${frames.size} fixture frames: " + "%.3f ms".format(medianMs))
        assertTrue("median build ${medianMs} ms should stay far under budget", medianMs < 20.0)
        assertTrue(abs(warm.lastBuildNanos) > 0)
    }
}
