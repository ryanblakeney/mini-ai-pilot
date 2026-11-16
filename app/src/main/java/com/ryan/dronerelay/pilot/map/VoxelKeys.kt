package com.ryan.dronerelay.pilot.map

/**
 * World point <-> voxel key helpers (MAP1_GUIDE.md steps 2 and 4b): floor-based cell index per
 * axis, three signed cell indices packed into one Long (21 bits/axis with a bias), the inverse
 * mapping back to the cell centre, and the dense ring slot map of the rolling window.
 */
object VoxelKeys {
    fun cellIndex(cfg: GridConfig, v: Float): Int = TODO("MAP-1 step 2: cell index = floor(v / cfg.cell), works for negatives — see docs/MAP1_GUIDE.md")

    fun keyOf(cfg: GridConfig, n: Float, e: Float, d: Float): Long = TODO("MAP-1 step 2: pack (cellN, cellE, cellD) into a Long with a bias so negatives stay ordered — see docs/MAP1_GUIDE.md")

    fun centerOf(cfg: GridConfig, key: Long): FloatArray = TODO("MAP-1 step 2: unpack key -> [(idx + 0.5f) * cfg.cell per axis] — see docs/MAP1_GUIDE.md")

    /**
     * Dense ring slot of a cell in the rolling window (step 4b, ROG-Map trick): per axis
     * `s = ((cell - origin) % N + N) % N` with N the ring size on that axis, then the flat slot
     * `(sD * ringY + sE) * ringX + sN`. Aliasing one ring-width away is the accepted trade-off.
     */
    fun ringSlot(cfg: GridConfig, cellIdx: IntArray, originIdx: IntArray): Long = TODO("MAP-1 step 4b: per-axis s=((cell-origin)%N+N)%N, flat (sD*ringY+sE)*ringX+sN — see docs/MAP1_GUIDE.md")
}
