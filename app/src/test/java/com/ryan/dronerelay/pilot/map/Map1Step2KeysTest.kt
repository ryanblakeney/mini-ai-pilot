package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 2 (docs/MAP1_GUIDE.md): voxel keys — floor across zero, distinct neighbour keys,
 * key round-trip through the cell centre, far cells collide with nothing.
 */
class Map1Step2KeysTest {
    private val cfg = GridConfig()

    @Test fun cellIndexFloorsAcrossZero() {
        assertEquals(1, VoxelKeys.cellIndex(cfg, 0.3f))
        assertEquals(-1, VoxelKeys.cellIndex(cfg, -0.01f))
        assertEquals(1, VoxelKeys.cellIndex(cfg, 0.25f))
        assertEquals(-1, VoxelKeys.cellIndex(cfg, -0.25f))
    }

    @Test fun neighbouringCellsGetDistinctKeys() {
        val base = VoxelKeys.keyOf(cfg, 1.1f, -2.3f, 0.7f)
        val seen = HashSet(setOf(base))
        for (delta in floatArrayOf(0.26f, -0.26f)) {
            assertTrue("n-neighbour key must differ", seen.add(VoxelKeys.keyOf(cfg, 1.1f + delta, -2.3f, 0.7f)))
            assertTrue("e-neighbour key must differ", seen.add(VoxelKeys.keyOf(cfg, 1.1f, -2.3f + delta, 0.7f)))
            assertTrue("d-neighbour key must differ", seen.add(VoxelKeys.keyOf(cfg, 1.1f, -2.3f, 0.7f + delta)))
        }
    }

    @Test fun keyRoundTripsThroughTheCellCentre() {
        fun expect(v: Float) = (Math.floor((v / cfg.cell).toDouble()) + 0.5) * cfg.cell
        val pts = listOf(Triple(-3.7f, 2.2f, 1.45f), Triple(0f, 0f, 0f), Triple(-25f, -25f, -10f))
        for ((n, e, d) in pts) {
            val c = VoxelKeys.centerOf(cfg, VoxelKeys.keyOf(cfg, n, e, d))
            assertEquals("($n,$e,$d) centre n", expect(n), c[0].toDouble(), 1e-3)
            assertEquals("($n,$e,$d) centre e", expect(e), c[1].toDouble(), 1e-3)
            assertEquals("($n,$e,$d) centre d", expect(d), c[2].toDouble(), 1e-3)
        }
    }

    @Test fun cellsTwoHundredMetresApartNeverCollide() {
        assertNotEquals(VoxelKeys.keyOf(cfg, 0f, 0f, 0f), VoxelKeys.keyOf(cfg, 200f, 200f, 200f))
    }
}
