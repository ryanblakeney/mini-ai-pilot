package com.ryan.dronerelay.world

/**
 * APP-VIZ V1 snapshot contract (docs/APPVIZ_DESIGN.md decisions 1-2): exactly what one
 * `{"rec":"f"}` line of an fpvlog/1 log describes (SPEC_fpvlog.md, frozen v1.0).
 * Replay and live both produce this type; the future MAP-1 grid will implement
 * [WorldSnapshotProvider]. Pure Kotlin — no android.* imports in this package.
 *
 * Arrays are not value-equals material; snapshots are write-once handoffs, identity is enough.
 */
class WorldSnapshot(
    val seq: Int,
    /** ms since header t0 (fpvlog `t` seconds * 1000). */
    val tMs: Long,
    val pose: Pose,
    val voxels: Voxels,
    /** null when the frame carries no `paths` block (planner not wired yet). */
    val paths: Paths?,
    /** current goal / predicted person position, null when absent. */
    val tgt: DoubleArray?,
    val tag: String?
)

/** Body pose in world NED; quaternion [w,x,y,z] (AirSim/DJI order). */
class Pose(val pos: DoubleArray, val quatWxyz: DoubleArray)

/**
 * Robot-centred grid snapshot as seen this frame. occ/free/unknown are flat index triples
 * (ix,iy,iz repeated); a voxel's world centre = `(idx + 0.5) * cell + origin` (spec rule).
 */
class Voxels(
    val occ: IntArray,
    val free: IntArray,
    val unknown: IntArray,
    val origin: DoubleArray,
    val cell: Double
)

/** Candidate fan / chosen path / backup stop path; each path a polyline of world points. */
class Paths(
    val candidates: List<List<DoubleArray>>,
    val chosen: List<DoubleArray>?,
    val backup: List<DoubleArray>?
)

/** Anything that can hand the world view its next frame (live grid or replay driver). */
fun interface WorldSnapshotProvider {
    /** Latest snapshot, or null when nothing has arrived yet. Must never block. */
    fun snapshot(): WorldSnapshot?
}

/** World centre of one voxel index triple — the single place the fpvlog formula lives. */
fun voxelCenter(ix: Int, iy: Int, iz: Int, cell: Double, origin: DoubleArray): DoubleArray =
    doubleArrayOf((ix + 0.5) * cell + origin[0], (iy + 0.5) * cell + origin[1], (iz + 0.5) * cell + origin[2])
