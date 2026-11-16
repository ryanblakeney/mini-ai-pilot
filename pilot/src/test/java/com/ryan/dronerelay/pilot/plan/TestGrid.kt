package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.MemoryGrid
import kotlin.math.floor

/**
 * Hand-made fixture grid for PLAN-3Da tests: a HashMap-backed three-state store keyed exactly
 * like the MAP-1 key pack (21 bits per axis, bias 1<<20). Stored state always wins; cells that
 * were never set are UNKNOWN. `update(pose, depth)` is a no-op — YOU paint this grid with
 * `set`/`box`/`line`, the sensor model does not.
 */
class TestGrid(override val cfg: GridConfig = GridConfig()) : MemoryGrid {
    private val cells = HashMap<Long, CellState>()

    fun set(n: Float, e: Float, d: Float, state: CellState) { cells[keyOf(n, e, d)] = state }

    /** Paint every cell in the half-open world box [n0,n1) x [e0,e1) x [d0,d1) (metres). */
    fun box(n0: Float, n1: Float, e0: Float, e1: Float, d0: Float, d1: Float, state: CellState) {
        var i = floor(n0 / cfg.cell).toInt()
        val iMax = floor((n1 - 1e-4f) / cfg.cell).toInt()
        var j = floor(e0 / cfg.cell).toInt()
        val jMax = floor((e1 - 1e-4f) / cfg.cell).toInt()
        var k = floor(d0 / cfg.cell).toInt()
        val kMax = floor((d1 - 1e-4f) / cfg.cell).toInt()
        while (i <= iMax) {
            var jj = j
            while (jj <= jMax) {
                var kk = k
                while (kk <= kMax) {
                    cells[keyIdx(i, jj, kk)] = state
                    kk++
                }
                jj++
            }
            i++
        }
    }

    /** Paint every cell the straight world segment from->to passes through (steps at cell/2). */
    fun line(from: RoutePoint, to: RoutePoint, state: CellState) {
        val horiz = kotlin.math.hypot((to.north - from.north).toDouble(), (to.east - from.east).toDouble())
        val vert = kotlin.math.abs((to.down - from.down).toDouble())
        val steps = maxOf(1, ((maxOf(horiz, vert) / (cfg.cell / 2f)).toInt()))
        for (s in 0..steps) {
            val t = s / steps.toFloat()
            set(from.north + t * (to.north - from.north), from.east + t * (to.east - from.east),
                from.down + t * (to.down - from.down), state)
        }
    }

    /** Fixture stand-in for the log-odds store: positive delta = hit -> OCCUPIED, negative -> FREE. */
    override fun updateCell(key: Long, delta: Float, nowMs: Long) {
        cells[key] = if (delta >= 0f) CellState.OCCUPIED else CellState.FREE
    }

    override fun queryCell(key: Long, nowMs: Long): CellState = cells[key] ?: CellState.UNKNOWN

    /** No sensor model here — this grid is painted by hand. */
    override fun update(pose: GridPose, depth: DepthFrame) {}

    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState =
        queryCell(keyOf(north, east, down), nowMs)

    override fun prune(pose: GridPose): Int = 0

    override fun occupiedCount(nowMs: Long): Int = cells.values.count { it == CellState.OCCUPIED }

    override fun toPly(path: String, nowMs: Long) {
        val sb = StringBuilder("ply\nformat ascii 1.0\nelement vertex ${occupiedCount(nowMs)}\nend_header\n")
        for ((key, state) in cells) {
            if (state != CellState.OCCUPIED) continue
            val c = centerOf(key)
            sb.append(c[0]).append(' ').append(c[1]).append(' ').append(c[2]).append('\n')
        }
        java.io.File(path).writeText(sb.toString())
    }

    // --- key pack (local copy of the MAP-1 convention: 21 bits/axis, bias 1<<20) ---
    private fun cellIdx(v: Float): Int = floor(v / cfg.cell).toInt()

    private fun keyIdx(i: Int, j: Int, k: Int): Long {
        val b = 1 shl 20
        return ((i + b).toLong() shl 42) or ((j + b).toLong() shl 21) or (k + b).toLong()
    }

    fun keyOf(n: Float, e: Float, d: Float): Long = keyIdx(cellIdx(n), cellIdx(e), cellIdx(d))

    private fun centerOf(key: Long): FloatArray {
        val b = 1 shl 20
        val m = (1 shl 21) - 1
        val i = ((key shr 42).toInt() and m) - b
        val j = ((key shr 21).toInt() and m) - b
        val k = (key.toInt() and m) - b
        return floatArrayOf((i + 0.5f) * cfg.cell, (j + 0.5f) * cfg.cell, (k + 0.5f) * cfg.cell)
    }
}
