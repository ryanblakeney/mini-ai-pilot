package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 7 (docs/MAP1_GUIDE.md — the heart of MAP-1): replay the synthetic 60-frame flight and
 * audit the world: walls land within a cell of the GT, the corridor stays known-free, no
 * OCCUPIED voxel floats off a real surface, everything is within the 15 m ray cap of a pose.
 *
 * Region note (v2): slant-range hits land EXACTLY on the surface planes, so OCCUPIED centres
 * sit on the first lattice cell behind each surface (wall n-centre 6.125, floor down-centre
 * 0.125). The audit boxes therefore bound that hit-cell lattice — a box reaching a full cell
 * past the surface would demand OCCUPIED behind the wall, which a correct walk never writes.
 */
class Map1Step7ReplayTest {
    @Test fun replayedWallsLandWhereTheyAre() {
        val fx = Map1Fixtures.loadSynthetic()
        val g = RollingGrid()
        for (i in fx.frames.indices) g.update(fx.frames[i], fx.depthFrame(i))
        val last = fx.frames.last().tMs

        val wall = Map1Fixtures.countStates(g, CenterBox(6.0f, 6.25f, -4.25f, 4.25f, -2.75f, -0.05f), last)
        assertTrue("north wall ${wall.occupied}/${wall.total} OCCUPIED (need >=85%)", wall.occupied >= 0.85 * wall.total)

        // the floor the horizon camera actually saw: the strip 3.67..6 m ahead of the flight line
        // (directly below the drone is outside the FOV and the wall blocks everything past n=6)
        val floor = Map1Fixtures.countStates(g, CenterBox(3.75f, 5.75f, -1.5f, 1.5f, 0.0f, 0.25f), last)
        assertTrue("floor under the flight line ${floor.occupied}/${floor.total} OCCUPIED (need >=60%)", floor.occupied >= 0.6 * floor.total)

        val corridor = Map1Fixtures.countStates(g, CenterBox(1.0f, 5.25f, -0.375f, 0.375f, -1.75f, -1.25f), last)
        assertTrue("corridor ${corridor.free}/${corridor.total} FREE (need >=80%)", corridor.free >= 0.8 * corridor.total)
        assertEquals("corridor must stay OCCUPIED-free", 0, corridor.occupied)

        // Exhaustive audit through query(): anything a correct update() can have hit lies within
        // the 15 m ray cap (+ one cell) of some pose (poses span n[0,4.5], e=0, down=-1.5), so
        // this box covers everything an OCCUPIED voxel could ever reach.
        val scan = CenterBox(-15.85f, 19.85f, -15.85f, 15.85f, -16.85f, 13.85f)
        var scanned = 0
        Map1Fixtures.forEachCellInBox(g, scan, last) { s, n, e, d ->
            if (s != CellState.OCCUPIED) return@forEachCellInBox
            scanned++
            val surf = Map1Fixtures.SYNTHETIC_BOXES.minOf { Map1Fixtures.distToBox(n, e, d, it) }
            assertTrue("OCCUPIED ($n,$e,$d) is $surf m off any real surface (max 0.75)", surf <= 0.75)
            val nearPose = fx.frames.any { p ->
                val dn = n - p.north; val de = e - p.east; val dd = d - p.down
                dn * dn + de * de + dd * dd <= 15.3 * 15.3
            }
            assertTrue("OCCUPIED ($n,$e,$d) farther than 15.3 m from every pose (ray cap is 15 m)", nearPose)
        }
        assertEquals("the scan must see every OCCUPIED voxel in the grid", g.occupiedCount(last), scanned)
    }
}
