package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 7 (docs/MAP1_GUIDE.md — the heart of MAP-1): replay the synthetic 60-frame flight and
 * audit the world: walls land within a cell of the GT, the corridor stays known-free, no
 * OCCUPIED voxel floats off a real surface, everything is within the rolling radius of a pose.
 */
class Map1Step7ReplayTest {
    @Test fun replayedWallsLandWhereTheyAre() {
        val fx = Map1Fixtures.loadSynthetic()
        val g = RollingGrid()
        for (i in fx.frames.indices) g.update(fx.frames[i], fx.depthFrame(i))
        val last = fx.frames.last().tMs

        val wall = Map1Fixtures.countStates(g, CenterBox(6.0f, 6.5f, -4.5f, 4.5f, -2.75f, -0.05f), last)
        assertTrue("north wall ${wall.occupied}/${wall.total} OCCUPIED (need >=85%)", wall.occupied >= 0.85 * wall.total)

        val floor = Map1Fixtures.countStates(g, CenterBox(-0.5f, 4.75f, -2.0f, 2.0f, 0.0f, 0.25f), last)
        assertTrue("floor under the flight line ${floor.occupied}/${floor.total} OCCUPIED (need >=60%)", floor.occupied >= 0.6 * floor.total)

        val corridor = Map1Fixtures.countStates(g, CenterBox(1.0f, 5.25f, -0.375f, 0.375f, -1.75f, -1.25f), last)
        assertTrue("corridor ${corridor.free}/${corridor.total} FREE (need >=80%)", corridor.free >= 0.8 * corridor.total)
        assertEquals("corridor must stay OCCUPIED-free", 0, corridor.occupied)

        // Exhaustive audit through query(): anything a correct update() can have hit lies within
        // maxRay + one cell of some pose (poses span n[0,4.5], e=0, down=-1.5), so this box covers all.
        val scan = CenterBox(-30.6f, 35.1f, -30.6f, 30.6f, -32.1f, 29.1f)
        var scanned = 0
        Map1Fixtures.forEachCellInBox(g, scan, last) { s, n, e, d ->
            if (s != CellState.OCCUPIED) return@forEachCellInBox
            scanned++
            val surf = Map1Fixtures.SYNTHETIC_BOXES.minOf { Map1Fixtures.distToBox(n, e, d, it) }
            assertTrue("OCCUPIED ($n,$e,$d) is $surf m off any real surface (max 0.75)", surf <= 0.75)
            val nearPose = fx.frames.any { p ->
                val dn = n - p.north; val de = e - p.east; val dd = d - p.down
                dn * dn + de * de + dd * dd <= 30.25 * 30.25
            }
            assertTrue("OCCUPIED ($n,$e,$d) farther than 30.25 m from every pose", nearPose)
        }
        assertEquals("the scan must see every OCCUPIED voxel in the grid", g.occupiedCount(last), scanned)
    }
}
