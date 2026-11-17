package com.ryan.dronerelay.pilot.map

/**
 * INT-1 speckle filter (0.14.0-field): a read-only view of a [MemoryGrid] in which an OCCUPIED cell with fewer than [minNeighbours] other occupied
 * cells within [radiusOf] cells (Chebyshev) is reported as UNKNOWN (never FREE: we do not know it is empty, only that a lone cell is not
 * trustworthy). [radiusOf] defaults to 1 (the 26-neighbourhood); the live map passes `RollingGrid::speckleRadiusCells` so far, sparsely sampled
 * returns are judged on a wider neighbourhood. Everything else delegates, so the planner / world view take this instead of the raw grid.
 */
class SpeckleView(private val g: MemoryGrid, private val minNeighbours: Int = 1, private val radiusOf: (Long) -> Int = { 1 }) : MemoryGrid by g {
    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState {
        val s = g.query(north, east, down, nowMs)
        if (s != CellState.OCCUPIED) return s
        return if (neighbours(VoxelKeys.keyOf(g.cfg, north, east, down), nowMs) >= minNeighbours) s else CellState.UNKNOWN
    }

    override fun queryCell(key: Long, nowMs: Long): CellState {
        val s = g.queryCell(key, nowMs)
        if (s != CellState.OCCUPIED) return s
        return if (neighbours(key, nowMs) >= minNeighbours) s else CellState.UNKNOWN
    }

    private fun neighbours(key: Long, nowMs: Long): Int {
        val r = radiusOf(key).coerceIn(1, 8)
        val i = VoxelKeys.idxN(key); val j = VoxelKeys.idxE(key); val k = VoxelKeys.idxD(key)
        var n = 0
        for (a in -r..r) for (b in -r..r) for (c in -r..r) {
            if (a == 0 && b == 0 && c == 0) continue
            if (g.queryCell(VoxelKeys.packIdx(i + a, j + b, k + c), nowMs) == CellState.OCCUPIED) { n++; if (n >= minNeighbours) return n }
        }
        return n
    }
}
