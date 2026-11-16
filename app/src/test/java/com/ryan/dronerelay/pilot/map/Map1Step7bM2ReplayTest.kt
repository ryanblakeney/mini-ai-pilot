package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 7b (docs/MAP1_GUIDE.md): replay the recorded M2 sim flight (47 GT-depth frames).
 * Soft bar: no crash, fast enough, thousands of occupied voxels, all inside the radius.
 * Opt-in visual check: run with -Dmap1.dumpPly=/tmp/m2.ply and open it in MeshLab — toPly is
 * never called by default, so the unimplemented step-9 stub stays untouched on CI.
 */
class Map1Step7bM2ReplayTest {
    @Test fun recordedM2ReplayFillsTheGridInsideTheRadius() {
        val fx = Map1Fixtures.loadM2Replay()
        val g = RollingGrid()
        val t0 = System.nanoTime()
        for (i in fx.frames.indices) g.update(fx.frames[i], fx.depthFrame(i))
        val secs = (System.nanoTime() - t0) / 1e9
        assertTrue("replay took ${secs}s — must stay well under 60 s", secs < 60.0)

        val last = fx.frames.last().tMs
        val occ = g.occupiedCount(last)
        assertTrue("expected >= 500 OCCUPIED voxels, got $occ", occ >= 500)

        // Poses span n[-1,5], e[7,15], down[-6.5,-3.9] -> anything written lies within ~31 m.
        val scan = CenterBox(-32.0f, 36.5f, -24.5f, 46.5f, -37.5f, 27.5f)
        var seen = 0
        Map1Fixtures.forEachCellInBox(g, scan, last) { s, n, e, d ->
            if (s != CellState.OCCUPIED) return@forEachCellInBox
            seen++
            val nearPose = fx.frames.any { p ->
                val dn = n - p.north; val de = e - p.east; val dd = d - p.down
                dn * dn + de * de + dd * dd <= 31.0 * 31.0
            }
            assertTrue("OCCUPIED ($n,$e,$d) more than 31 m from every pose", nearPose)
        }
        assertEquals("the scan must see every OCCUPIED voxel in the grid", occ, seen)

        val dump = System.getProperty("map1.dumpPly")?.takeIf { it.isNotBlank() }
        if (dump != null) g.toPly(dump, last)
        println("m2 replay: ${fx.frames.size} frames in ${"%.1f".format(secs)} s, occupied=$occ")
    }
}
