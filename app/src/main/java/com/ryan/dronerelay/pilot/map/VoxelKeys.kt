package com.ryan.dronerelay.pilot.map

/**
 * World point <-> voxel key helpers (MAP1_GUIDE.md step 2): floor-based cell index per axis,
 * three signed cell indices packed into one Long (21 bits/axis with a bias), and the inverse
 * mapping back to the cell centre.
 */
object VoxelKeys {
    fun cellIndex(cfg: GridConfig, v: Float): Int = TODO("MAP-1 step 2: cell index = floor(v / cfg.cell), works for negatives — see docs/MAP1_GUIDE.md")

    fun keyOf(cfg: GridConfig, n: Float, e: Float, d: Float): Long = TODO("MAP-1 step 2: pack (cellN, cellE, cellD) into a Long with a bias so negatives stay ordered — see docs/MAP1_GUIDE.md")

    fun centerOf(cfg: GridConfig, key: Long): FloatArray = TODO("MAP-1 step 2: unpack key -> [(idx + 0.5f) * cfg.cell per axis] — see docs/MAP1_GUIDE.md")
}
