package com.ryan.dronerelay.pilot.map

// MAP-1 spike contracts — see docs/MAP1_GUIDE.md and docs/M5_DESIGN.md (§3-§5).
// Do not change these signatures: the Map1Step*Test suite compiles against them.

/**
 * Drone pose in the local NED world frame (metres, origin = home fix).
 * x = north, y = east, z = down (down is POSITIVE downward). `yawDeg` is clockwise from
 * north; `camPitchDeg` is camera pitch where NEGATIVE means looking down (M5_DESIGN §3-§4).
 */
data class GridPose(val tMs: Long, val north: Float, val east: Float, val down: Float, val yawDeg: Float, val camPitchDeg: Float) {
    val valid: Boolean get() = north.isFinite() && east.isFinite() && down.isFinite() && yawDeg.isFinite() && camPitchDeg.isFinite()
}

/**
 * Metric depth image in metres (row-major `meters[row * width + col]`), with the pinhole
 * intrinsics that produced it (M5_DESIGN §4). Non-finite values mean "no return" (sky).
 */
class DepthFrame(val tMs: Long, val width: Int, val height: Int, val fx: Float, val fy: Float, val cx: Float, val cy: Float, val meters: FloatArray) {
    fun at(row: Int, col: Int): Float = meters[row * width + col]
}

/** Three-state view of a voxel. UNKNOWN includes "never seen" — unknown is NOT free (M5_DESIGN §5). */
enum class CellState { UNKNOWN, FREE, OCCUPIED }

/** All grid constants; the defaults are the ones MAP1_GUIDE.md and the step tests assume (§5). */
data class GridConfig(val cell: Float = 0.25f, val radius: Float = 30f, val lHit: Float = 0.85f, val lFree: Float = -0.35f, val lMin: Float = -2f, val lMax: Float = 3f, val occAt: Float = 1.0f, val freeAt: Float = -0.5f, val decayTauMs: Long = 25_000L, val maxRayM: Float = 30f, val minRayM: Float = 0.4f, val raysX: Int = 64, val raysY: Int = 36)

/**
 * The rolling, forgetting 3-D memory grid (MAP-1). Ryan implements it in `RollingGrid.kt`;
 * each behaviour lands with its step in docs/MAP1_GUIDE.md (steps 3, 4, 6, 7, 9).
 */
interface MemoryGrid {
    val cfg: GridConfig
    fun updateCell(key: Long, delta: Float, nowMs: Long)
    fun queryCell(key: Long, nowMs: Long): CellState
    fun update(pose: GridPose, depth: DepthFrame)
    fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState
    fun prune(pose: GridPose): Int
    fun occupiedCount(nowMs: Long): Int
    fun toPly(path: String, nowMs: Long)
}
