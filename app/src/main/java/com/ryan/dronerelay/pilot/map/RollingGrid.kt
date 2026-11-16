package com.ryan.dronerelay.pilot.map

/**
 * The rolling 3-D memory grid Ryan implements step-by-step (docs/MAP1_GUIDE.md):
 * log-odds store + decay (step 3), time/prune/world query (step 4), raycast update (step 6),
 * replay validation lives in the tests (step 7), PLY export (step 9).
 */
class RollingGrid(override val cfg: GridConfig = GridConfig()) : MemoryGrid {
    override fun updateCell(key: Long, delta: Float, nowMs: Long) {
        TODO("MAP-1 step 3: l = clamp(decay(stored) + delta, lMin, lMax); store l and lastSeen = nowMs — see docs/MAP1_GUIDE.md")
    }

    override fun queryCell(key: Long, nowMs: Long): CellState = TODO("MAP-1 step 3: read-only effective l = stored * exp(-age/tau); thresholds occAt/freeAt; absent -> UNKNOWN — see docs/MAP1_GUIDE.md")

    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState = TODO("MAP-1 step 4: keyOf -> queryCell — see docs/MAP1_GUIDE.md")

    override fun prune(pose: GridPose): Int = TODO("MAP-1 step 4: drop voxels > radius from pose centre and |l_eff| < 0.05; return count dropped — see docs/MAP1_GUIDE.md")

    override fun occupiedCount(nowMs: Long): Int = TODO("MAP-1 step 4: count voxels whose effective state at nowMs is OCCUPIED — see docs/MAP1_GUIDE.md")

    override fun update(pose: GridPose, depth: DepthFrame) {
        TODO("MAP-1 step 6: skip invalid pose; march each CameraRays ray cell/2, FREE before hit, OCCUPIED at hit; trust nothing below minRayM — see docs/MAP1_GUIDE.md")
    }

    override fun toPly(path: String, nowMs: Long) {
        TODO("MAP-1 step 9: one point per OCCUPIED centre with +Z-up flip for MeshLab — see docs/MAP1_GUIDE.md")
    }
}
