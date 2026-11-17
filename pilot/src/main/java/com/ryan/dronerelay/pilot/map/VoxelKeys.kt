package com.ryan.dronerelay.pilot.map

import kotlin.math.floor

/**
 * World point <-> voxel key helpers (MAP1_GUIDE.md steps 2 and 4b): floor-based cell index per
 * axis, three signed cell indices packed into one Long (21 bits/axis with a bias), the inverse
 * mapping back to the cell centre, and the dense ring slot map of the rolling window.
 */
object VoxelKeys {
    private const val BITS = 21
    private const val BIAS = 1 shl (BITS - 1)          // 1_048_576 cells = +-262 km at 0.25 m
    private const val MASK = (1L shl BITS) - 1

    fun cellIndex(cfg: GridConfig, v: Float): Int = floor(v / cfg.cell).toInt()

    fun packIdx(n: Int, e: Int, d: Int): Long =
        (((n + BIAS).toLong() and MASK) shl (2 * BITS)) or (((e + BIAS).toLong() and MASK) shl BITS) or ((d + BIAS).toLong() and MASK)

    fun keyOf(cfg: GridConfig, n: Float, e: Float, d: Float): Long =
        packIdx(cellIndex(cfg, n), cellIndex(cfg, e), cellIndex(cfg, d))

    fun idxN(key: Long): Int = ((key shr (2 * BITS)) and MASK).toInt() - BIAS
    fun idxE(key: Long): Int = ((key shr BITS) and MASK).toInt() - BIAS
    fun idxD(key: Long): Int = (key and MASK).toInt() - BIAS

    fun centerOf(cfg: GridConfig, key: Long): FloatArray =
        floatArrayOf((idxN(key) + 0.5f) * cfg.cell, (idxE(key) + 0.5f) * cfg.cell, (idxD(key) + 0.5f) * cfg.cell)

    /**
     * Dense ring slot of a cell in the rolling window (step 4b, ROG-Map trick): per axis
     * `s = ((cell - origin) % N + N) % N` with N the ring size on that axis, then the flat slot
     * `(sD * ringY + sE) * ringX + sN`. Aliasing one ring-width away is the accepted trade-off.
     */
    fun ringSlot(cfg: GridConfig, cellIdx: IntArray, originIdx: IntArray): Long {
        val sN = Math.floorMod(cellIdx[0] - originIdx[0], cfg.ringX).toLong()
        val sE = Math.floorMod(cellIdx[1] - originIdx[1], cfg.ringY).toLong()
        val sD = Math.floorMod(cellIdx[2] - originIdx[2], cfg.ringZ).toLong()
        return (sD * cfg.ringY + sE) * cfg.ringX + sN
    }
}
