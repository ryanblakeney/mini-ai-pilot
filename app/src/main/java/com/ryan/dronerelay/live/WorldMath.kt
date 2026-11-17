package com.ryan.dronerelay.live

import java.nio.ByteBuffer
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** The nearest obstacle in the corridor ahead, in metres (World view readout + log). */
data class AheadObstacle(val distM: Float, val widthM: Float, val heightM: Float, val topAboveAircraftM: Float, val bottomAboveAircraftM: Float, val cells: Int)

object WorldMath {
    const val CORRIDOR_HALF_WIDTH_M = 3f
    const val CORRIDOR_HALF_HEIGHT_M = 3f
    const val MAX_AHEAD_M = 40f

    /** Ahead / right / up of a world point relative to the aircraft (heading-up frame). */
    fun toBodyFrame(n: Float, e: Float, d: Float, an: Float, ae: Float, ad: Float, yawDeg: Float): FloatArray {
        val h = Math.toRadians(yawDeg.toDouble()); val dn = n - an; val de = e - ae
        val ahead = (dn * cos(h) + de * sin(h)).toFloat(); val right = (-dn * sin(h) + de * cos(h)).toFloat()
        return floatArrayOf(ahead, right, -(d - ad))
    }

    /**
     * Nearest obstacle ahead: occupied cells inside the drone corridor (+-[CORRIDOR_HALF_WIDTH_M] sideways, +-[CORRIDOR_HALF_HEIGHT_M] vertically, up to
     * [MAX_AHEAD_M]); the cluster that contains the nearest cell is grown (cells within 0.6 m of each other) and measured: distance to its nearest cell,
     * widest sideways extent, vertical extent (top/bottom relative to the aircraft). [cells] = n,e,d centre triples. Null = nothing ahead.
     */
    fun nearestAhead(cells: FloatArray, an: Float, ae: Float, ad: Float, yawDeg: Float): AheadObstacle? {
        val m = cells.size / 3
        // all cells in a wider search box (corridor +2 m so clusters can be measured), body frame
        val ahead = FloatArray(m); val right = FloatArray(m); val up = FloatArray(m); var cnt = 0
        var best = -1; var bestAhead = Float.MAX_VALUE
        for (i in 0 until m) {
            val b = toBodyFrame(cells[3 * i], cells[3 * i + 1], cells[3 * i + 2], an, ae, ad, yawDeg)
            if (b[0] < 0.2f || b[0] > MAX_AHEAD_M + 3f || abs(b[1]) > CORRIDOR_HALF_WIDTH_M + 3f || abs(b[2]) > CORRIDOR_HALF_HEIGHT_M + 6f) continue
            ahead[cnt] = b[0]; right[cnt] = b[1]; up[cnt] = b[2]
            if (abs(b[1]) <= CORRIDOR_HALF_WIDTH_M && abs(b[2]) <= CORRIDOR_HALF_HEIGHT_M && b[0] <= MAX_AHEAD_M && b[0] < bestAhead) { bestAhead = b[0]; best = cnt }
            cnt++
        }
        if (best < 0) return null
        // grow the cluster by spatial hashing (0.6 m neighbourhood)
        val cell = 0.6f
        val grid = HashMap<Long, ArrayList<Int>>()
        fun key(a: Float, r: Float, u: Float): Long = ((Math.floor((a / cell).toDouble()).toLong() and 0x1FFFFF) shl 42) or ((Math.floor((r / cell).toDouble()).toLong() and 0x1FFFFF) shl 21) or (Math.floor((u / cell).toDouble()).toLong() and 0x1FFFFF)
        for (i in 0 until cnt) grid.getOrPut(key(ahead[i], right[i], up[i])) { ArrayList() }.add(i)
        val seen = BooleanArray(cnt); val stack = ArrayDeque<Int>(); stack.add(best); seen[best] = true
        var minA = Float.MAX_VALUE; var minR = Float.MAX_VALUE; var maxR = -Float.MAX_VALUE; var minU = Float.MAX_VALUE; var maxU = -Float.MAX_VALUE; var n = 0
        while (stack.isNotEmpty()) {
            val i = stack.removeLast(); n++
            minA = minOf(minA, ahead[i]); minR = minOf(minR, right[i]); maxR = maxOf(maxR, right[i]); minU = minOf(minU, up[i]); maxU = maxOf(maxU, up[i])
            for (da in -1..1) for (dr in -1..1) for (du in -1..1) {
                val lst = grid[key(ahead[i] + da * cell, right[i] + dr * cell, up[i] + du * cell)] ?: continue
                for (j in lst) if (!seen[j] && hypot(hypot((ahead[j] - ahead[i]).toDouble(), (right[j] - right[i]).toDouble()), (up[j] - up[i]).toDouble()) <= cell) { seen[j] = true; stack.add(j) }
            }
        }
        val c = 0.25f   // a cell centre represents a 0.25 m cube
        return AheadObstacle(bestAhead, (maxR - minR) + c, (maxU - minU) + c, maxU + c / 2, minU - c / 2, n)
    }
}

/** BT.601 luma downsample for parallax: reads only the Y plane (first srcW*srcH bytes of a planar / semi-planar YUV buffer) at the sampled pixels. */
object GrayConverter {
    fun toGray(buf: ByteBuffer, srcW: Int, srcH: Int, outW: Int, outH: Int, out: ByteArray): Boolean {
        if (buf.remaining() < srcW * srcH || out.size < outW * outH) return false
        val base = buf.position()
        for (y in 0 until outH) {
            val sy = y * srcH / outH
            for (x in 0 until outW) out[y * outW + x] = buf.get(base + sy * srcW + x * srcW / outW)
        }
        return true
    }
}
