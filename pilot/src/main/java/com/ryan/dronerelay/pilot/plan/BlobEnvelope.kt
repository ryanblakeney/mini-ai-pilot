package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min

/**
 * FIX 6 (t_bd5a3add, smoke19 seed 5000): MAP-BLOB SUPPORT for the crash-contact envelope.
 *
 * WHY: the depth bridge maps a thin true pole (0.12 m) as a smeared OCC blob whose cells sit
 * 0.4-0.9 m off the pole's TRUE volume (angle smear + 0.25 m quantization; smoke19 evidence:
 * the true pole hung 0.40 m from the nearest OCC cell, and committed polylines honored 0.65 m
 * per-cell while crossing the true pole at 0.013-0.384 m, gt_viol 25 ticks). CrashEnvelope is
 * EXACT w.r.t. the mapped cell volumes — that is precisely the problem: exactness against a
 * volume the sensor is provably allowed to misplace by half a metre. What the verdict measures
 * is the TRUE box, so the commit gate must certify against the obstacle the map is really
 * pointing at: the whole connected OCC blob, not the individual smeared cells whose internal
 * pocket can hide the true surface (smoke19's leaked points sat 0.778-0.903 m from every mapped
 * cell while the pole filled the pocket between them and the true obstacle).
 *
 * RULE: a point p is blob-blocked when it keeps less than [radius] metres from the SOLID OCC
 * blob near p. Solid blob = per-layer occupied footprint closed on the lattice: dilate the
 * layer's OCCUPIED cells by the square lattice window [-s..+s]^2 and erode back by the same
 * window, with half-side s = ceil((radius + LATTICE_SLACK)/cell) — at radius 0.65 and 0.25 m
 * cells s = 3, so any axis-aligned slot/pocket INSIDE one blob up to 2s+1 = 7 cells (1.75 m)
 * wide counts as solid. 1.75 m is exactly the narrowest slot the FIX-1 route inflation can
 * itself route (A* at routeMargin 0.65 needs ~0.875 m of clearance to its coarse centres), so
 * no route A* can emit through a mapped slot stays committable — the class of lane where a
 * 0.5-0.9 m map error can hide the verdict's true box is uniformly refused. Straight/rectangular
 * faces are closing-INVARIANT (no growth at all): open corridor space beside a flat wall and
 * the space between separate obstacles are untouched; the square window is conservative toward
 * FREE on diagonal pockets (fills strictly less than a disk), and per-blob growth is capped at
 * ~2 m total reach (design cap: s <= 4 -> r + s*cell <= ~1.65 m of probing + the radius).
 *
 * COST: membership materialized as CLOSED CHUNKS — an 8x8-cell (2 m) chunk per down-layer,
 * built on first query and cached for the cycle (epoch = nowMs, the injected clock; single
 * planner thread, same idiom as RyanAstar's generation stamps). A cheap bucket trigger (1 m
 * super-cells, cached) skips points whose raw clearance exceeds radius + s*cell + 2 cells —
 * closed cells never lie further than the closing half-side from a raw cell, so those points
 * cannot be inside any closed pocket. Chunk build = (CHUNK+2M)^2 grid queries + two separable
 * boolean passes (dil/max then erode/min over the square window). Decisions in the outermost
 * margin band of a chunk are conservative-toward-FREE when the blob continues past the scan
 * window (documented, same-direction conservatism as the closing itself).
 */
object BlobEnvelope {
    /** Lattice slack added to the radius for the closing half-side (m). Chosen so the closing
     *  half-side s*cell >= r + 0.75*cell: at r 0.65 this is s=4, so the solid-closing threshold
     *  (slots up to 2*s = 8 cells = 2.0 m) sits just ABOVE the narrowest slot the FIX-1 route
     *  inflation lets A* emit (routeMargin 0.65 needs ~1.75 m) — every slot the search can
     *  route through a mapped blob is refused by the gate, which is the fix's whole point. */
    const val LATTICE_SLACK = 0.35f
    /** Design cap on the closing half-side reach s*cell (m). */
    const val CLOSING_MAX = 1.0f
    private const val CHUNK = 8            // fine cells per chunk edge (2 m at 0.25 m cells)
    private const val BUCKET = 4           // trigger super-cell edge (1 m at 0.25 m cells)
    private const val EPS = 1e-5f          // same inclusive-boundary convention as CrashEnvelope

    private class Chunk(val ci: Int, val cj: Int, val cd: Int, val margin: Int, val w: Int, val closed: BooleanArray)

    private var epoch = Long.MIN_VALUE
    private val chunks = HashMap<Long, Chunk>()
    private val buckets = HashMap<Long, Boolean>()
    private var closeR = -1f               // s*cell currently built
    private var closeS = 0                 // closing half-side in cells
    private var closeCell = -1f

    /** True when NO point of [pts] sits inside the solid-blob envelope. */
    fun polylineBlobClear(grid: GridView, pts: List<RoutePoint>, radius: Float, nowMs: Long, cell: Float): Boolean {
        for (p in pts) if (!pointBlobClear(grid, p.north, p.east, p.down, radius, nowMs, cell)) return false
        return true
    }

    /** True when the point keeps [radius] metres from every solid OCC blob near it. */
    fun pointBlobClear(grid: GridView, n: Float, e: Float, d: Float, radius: Float, nowMs: Long, cell: Float): Boolean {
        if (radius <= 0f) return true
        if (epoch != nowMs) { chunks.clear(); buckets.clear(); epoch = nowMs }
        if (!setup(radius, cell)) return true
        val sCell = closeS * cell
        // Trigger: closed cells lie within s cells of a raw cell; beyond radius + s*cell +
        // 2 cells of raw occupancy the point cannot touch the envelope of any closed pocket.
        val trig = radius + sCell + 2f * cell
        val kLo = floor((d - radius) / cell).toInt(); val kHi = floor((d + radius) / cell).toInt()
        if (!rawNear(grid, n, e, d, kLo, kHi, trig, nowMs, cell)) return true

        val r2 = radius * radius + EPS
        val i0 = floor(n / cell).toInt(); val j0 = floor(e / cell).toInt()
        val rad = (radius / cell).toInt() + 1
        for (k in kLo..kHi) {
            val dd = max(max(k * cell - d, d - (k + 1) * cell), 0f)
            val dd2 = dd * dd
            if (dd2 > r2) continue
            val ciLo = Math.floorDiv(i0 - rad, CHUNK); val ciHi = Math.floorDiv(i0 + rad, CHUNK)
            val cjLo = Math.floorDiv(j0 - rad, CHUNK); val cjHi = Math.floorDiv(j0 + rad, CHUNK)
            var ci = ciLo
            while (ci <= ciHi) {
                var cj = cjLo
                while (cj <= cjHi) {
                    val ch = chunkAt(grid, k, ci, cj, nowMs, cell)
                    val iLo = max(i0 - rad, ci * CHUNK); val iHi = min(i0 + rad, ci * CHUNK + CHUNK - 1)
                    val jLo = max(j0 - rad, cj * CHUNK); val jHi = min(j0 + rad, cj * CHUNK + CHUNK - 1)
                    var i = iLo
                    while (i <= iHi) {
                        val a0 = i * cell
                        val gn = max(max(a0 - n, n - (a0 + cell)), 0f); val gn2 = gn * gn
                        var j = jLo
                        while (j <= jHi) {
                            if (ch.closed[(i - ci * CHUNK) * CHUNK + (j - cj * CHUNK)]) {
                                val b0 = j * cell
                                val ge = max(max(b0 - e, e - (b0 + cell)), 0f)
                                if (gn2 + ge * ge + dd2 <= r2) return false
                            }
                            j++
                        }
                        i++
                    }
                    cj++
                }
                ci++
            }
        }
        return true
    }

    // --- internals ---

    /** (Re)build the closing half-side for this (radius, cell); false = nothing can ever close. */
    private fun setup(radius: Float, cell: Float): Boolean {
        val target = ceil((radius + LATTICE_SLACK) / cell - 1e-6f).toInt()
        val capped = min(target, (CLOSING_MAX / cell).toInt())
        if (capped < 1) return false
        if (capped != closeS || cell != closeCell) { closeS = capped; closeCell = cell; closeR = capped * cell }
        return true
    }

    /** Square closing (dilate then erode by [-s..+s]^2) of one down-layer's occupancy in a chunk. */
    private fun chunkAt(grid: GridView, k: Int, ci: Int, cj: Int, nowMs: Long, cell: Float): Chunk {
        val key = key3(k, ci, cj)
        chunks[key]?.let { return it }
        val s = closeS
        val m = 2 * s + 1                       // raw scan margin: dilate needs s, erode s more
        val w = CHUNK + 2 * m
        val raw = BooleanArray(w * w)
        var u = 0
        while (u < w) {
            val i = ci * CHUNK - m + u
            val cn = (i + 0.5f) * cell
            var v = 0
            while (v < w) {
                val j = cj * CHUNK - m + v
                if (grid.query(cn, (j + 0.5f) * cell, (k + 0.5f) * cell, nowMs) == CellState.OCCUPIED) raw[u * w + v] = true
                v++
            }
            u++
        }
        // Separable square passes: dilate = max (any), then erode = min (all).
        val dil = BooleanArray(w * w)
        // horizontal dilation of raw into tmp, then vertical into dil
        val tmp = BooleanArray(w * w)
        u = 0
        while (u < w) {
            var v = 0
            while (v < w) {
                if (raw[u * w + v]) {
                    var dv = -s
                    while (dv <= s) {
                        val vv = v + dv
                        if (vv in 0 until w) tmp[u * w + vv] = true
                        dv++
                    }
                }
                v++
            }
            u++
        }
        u = 0
        while (u < w) {
            var v = 0
            while (v < w) {
                if (tmp[u * w + v]) {
                    var du = -s
                    while (du <= s) {
                        val uu = u + du
                        if (uu in 0 until w) dil[uu * w + v] = true
                        du++
                    }
                }
                v++
            }
            u++
        }
        val closed = BooleanArray(CHUNK * CHUNK)
        var cu = 0
        while (cu < CHUNK) {
            var cv = 0
            while (cv < CHUNK) {
                val au = cu + m; val av = cv + m
                var ok = true
                var du = -s
                while (du <= s && ok) {
                    var dv = -s
                    while (dv <= s && ok) {
                        val uu = au + du; val vv = av + dv
                        if (uu < 0 || uu >= w || vv < 0 || vv >= w || !dil[uu * w + vv]) ok = false
                        dv++
                    }
                    du++
                }
                if (ok) closed[cu * CHUNK + cv] = true
                cv++
            }
            cu++
        }
        val ch = Chunk(ci, cj, k, m, w, closed)
        chunks[key] = ch
        return ch
    }

    /** Cached 1 m bucket OCC-presence over the point's envelope layers. */
    private fun rawNear(grid: GridView, n: Float, e: Float, d: Float, kLo: Int, kHi: Int, trig: Float, nowMs: Long, cell: Float): Boolean {
        val bLo = Math.floorDiv(floor((n - trig) / cell).toInt(), BUCKET)
        val bHi = Math.floorDiv(floor((n + trig) / cell).toInt(), BUCKET)
        val cLo = Math.floorDiv(floor((e - trig) / cell).toInt(), BUCKET)
        val cHi = Math.floorDiv(floor((e + trig) / cell).toInt(), BUCKET)
        var bi = bLo
        while (bi <= bHi) {
            var bj = cLo
            while (bj <= cHi) {
                for (k in kLo..kHi) {
                    if (bucket(grid, k, bi, bj, nowMs, cell)) return true
                }
                bj++
            }
            bi++
        }
        return false
    }

    private fun bucket(grid: GridView, k: Int, bi: Int, bj: Int, nowMs: Long, cell: Float): Boolean {
        val key = key3(k, bi, bj)
        buckets[key]?.let { return it }
        var hit = false
        var u = 0
        while (u < BUCKET && !hit) {
            val i = bi * BUCKET + u
            val cn = (i + 0.5f) * cell
            var v = 0
            while (v < BUCKET && !hit) {
                val j = bj * BUCKET + v
                if (grid.query(cn, (j + 0.5f) * cell, (k + 0.5f) * cell, nowMs) == CellState.OCCUPIED) hit = true
                v++
            }
            u++
        }
        buckets[key] = hit
        return hit
    }

    private fun key3(a: Int, b: Int, c: Int): Long =
        (a.toLong() * 1000003L) xor (((b.toLong() * 31L) shl 21) xor c.toLong())
}
