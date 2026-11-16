package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 7b (docs/MAP1_GUIDE.md): replay the recorded M2 sim flight (47 GT-depth frames).
 * Soft bar: no crash, fast enough, at least 200 occupied voxels within the window (rays cap
 * at 15 m), every OCCUPIED cell centre the query can see within 15.3 m of some pose.
 * Opt-in visual check: run with -Dmap1.dumpPly=/tmp/m2.ply and open it in MeshLab — toPly is
 * never called by default, so the unimplemented step-9 stub stays untouched on CI.
 */
class Map1Step7bM2ReplayTest {
    @Test fun recordedM2ReplayFillsTheGridInsideTheRayCap() {
        val fx = Map1Fixtures.loadM2Replay()
        val g = RollingGrid()
        val t0 = System.nanoTime()
        for (i in fx.frames.indices) g.update(fx.frames[i], fx.depthFrame(i))
        val secs = (System.nanoTime() - t0) / 1e9
        assertTrue("replay took ${secs}s — must stay well under 60 s", secs < 60.0)

        val last = fx.frames.last().tMs
        val occ = g.occupiedCount(last)
        assertTrue("expected >= 200 OCCUPIED voxels, got $occ", occ >= 200)

        // Poses span n[-1,5], e[7,15], down[-6.5,-3.9] -> with the 15 m ray cap anything
        // written lies within ~15.3 m of a pose. (No scanned==occupied equality here: the
        // ±15 m ring-window guard makes query refuse far cells the ring may still store.)
        val scan = CenterBox(-16.4f, 21.4f, -23.4f, 31.4f, -20.4f, 9.9f)
        Map1Fixtures.forEachCellInBox(g, scan, last) { s, n, e, d ->
            if (s != CellState.OCCUPIED) return@forEachCellInBox
            val nearPose = fx.frames.any { p ->
                val dn = n - p.north; val de = e - p.east; val dd = d - p.down
                dn * dn + de * de + dd * dd <= 15.3 * 15.3
            }
            assertTrue("OCCUPIED ($n,$e,$d) more than 15.3 m from every pose", nearPose)
        }

        val dump = System.getProperty("map1.dumpPly")?.takeIf { it.isNotBlank() }
        if (dump != null) g.toPly(dump, last)
        println("m2 replay: ${fx.frames.size} frames in ${"%.1f".format(secs)} s, occupied=$occ")
    }
}
