package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 4b (docs/MAP1_GUIDE.md): the dense ring slot map of the 120x120x40 rolling window
 * (ROG-Map trick, Usenko et al. 2017): per-axis `s = ((cell - origin) % N + N) % N`, flat
 * `(sD * ringY + sE) * ringX + sN`. Moving the drone copies nothing — every window cell's
 * slot just shifts deterministically when the origin advances.
 */
class Map1Step4bRingTest {
    private val cfg = GridConfig()
    private val ringVolume = 120L * 120 * 40 // ringX * ringY * ringZ = 576000 slots

    @Test fun slotsStayInsideTheRingVolume() {
        val origins = listOf(intArrayOf(0, 0, 0), intArrayOf(-7, -3, -2), intArrayOf(100, 100, 37))
        val cells = listOf(intArrayOf(0, 0, 0), intArrayOf(-1, -1, -1), intArrayOf(-250, -250, -20), intArrayOf(59, 59, 19), intArrayOf(4096, -4096, 1000))
        for (o in origins) for (c in cells) {
            val s = VoxelKeys.ringSlot(cfg, c, o)
            assertTrue("slot $s for cell ${c.toList()} origin ${o.toList()} must be >= 0", s >= 0L)
            assertTrue("slot $s for cell ${c.toList()} origin ${o.toList()} must be < $ringVolume", s < ringVolume)
        }
    }

    @Test fun negativeCellsAndOriginsAreHandledWithoutCrashing() {
        // modulo of negatives must be folded back with +N — e.g. cell -5 vs origin 0 on the
        // N axis maps to s = ((-5 % 120) + 120) % 120 = 115, not -5.
        val s = VoxelKeys.ringSlot(cfg, intArrayOf(-5, -5, -5), intArrayOf(0, 0, 0))
        assertTrue("negative-operand slot $s out of range", s in 0 until ringVolume)
        val s2 = VoxelKeys.ringSlot(cfg, intArrayOf(0, 0, 0), intArrayOf(-5, -5, -5))
        assertTrue("negative-origin slot $s2 out of range", s2 in 0 until ringVolume)
    }

    @Test fun originCellMapsToSlotZero() {
        assertEquals(0L, VoxelKeys.ringSlot(cfg, intArrayOf(17, 23, 9), intArrayOf(17, 23, 9)))
        assertEquals(0L, VoxelKeys.ringSlot(cfg, intArrayOf(-4, -11, -3), intArrayOf(-4, -11, -3)))
    }

    @Test fun aFullWindowRowMapsOneToOneToSlots() {
        // the 120 cells of one full window row (N spans the whole ringX, E/D fixed) must be
        // 120 DISTINCT slots — the window never aliases within itself.
        val oN = -13 // deliberately negative origin
        val slots = HashSet<Long>()
        for (i in 0 until 120) slots.add(VoxelKeys.ringSlot(cfg, intArrayOf(oN + i, 5, 7), intArrayOf(oN, 2, 1)))
        assertEquals("a 120-cell window row must occupy 120 distinct slots", 120, slots.size)
    }

    @Test fun cellsOneRingWidthApartAliasToTheSameSlot() {
        // documented alias (M5_DESIGN §5): a world cell exactly ringX away from its witness
        // maps to the same slot — harmless while decay (25 s) is much faster than crossing 30 m.
        val origin = intArrayOf(10, 0, 0)
        val a = VoxelKeys.ringSlot(cfg, intArrayOf(10 + 60, 3, 3), origin)
        val b = VoxelKeys.ringSlot(cfg, intArrayOf(10 + 60 + 120, 3, 3), origin)
        assertEquals("cells (oN+60) and (oN+60+ringX) must share one slot", a, b)
    }

    @Test fun originAdvanceShiftsEveryWindowCellByExactlyOne() {
        // advance the origin one cell: every window cell's sN shifts down by one, modulo 120 —
        // the window rolls with zero copying. (Flat slot mod ringX == sN, E/D fixed.)
        val oN = -4; val eO = 2; val dO = -1
        for (i in 0 until 120) {
            val cell = intArrayOf(oN + i, eO, dO)
            val s0 = VoxelKeys.ringSlot(cfg, cell, intArrayOf(oN, eO, dO))
            val s1 = VoxelKeys.ringSlot(cfg, cell, intArrayOf(oN + 1, eO, dO))
            val sN0 = s0 % 120L
            val sN1 = s1 % 120L
            assertEquals("origin +1 must shift cell ${cell.toList()} one slot back in N (mod 120)",
                ((sN0 - 1) + 120) % 120, sN1)
        }
    }
}
