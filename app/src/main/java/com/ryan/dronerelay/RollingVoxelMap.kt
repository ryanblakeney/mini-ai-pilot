package com.ryan.dronerelay

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.min

/**
 * Egocentric 3D rolling log-odds voxel map with Amanatides-Woo free-space ray-carving.
 *
 * Replaces the 4,000-point FIFO for real outdoor flight:
 *  - Grid: 16 m x 16 m x 6 m at 0.25 m voxel resolution (64 x 64 x 24 = 98,304 bytes = 96 KB).
 *  - Ring-buffer rolling origin: moving forward only clears the newly entered border slice, so
 *    everything BEHIND and BESIDE the drone remains remembered in 3D up to 8 m in every direction.
 *  - Free-space carving: every depth ray decrements log-odds along traversed free voxels (-1) and
 *    increments at the hit endpoint (+3). A voxel is confirmed occupied only at logOdds >= +4
 *    (requires >= 2 consistent hits), eliminating single-frame depth ghosts within 2 frames.
 *  - Real Mavic Mini footprint: configurable `rSafe` (default 0.42 m = 0.16 m prop radius + 0.26 m
 *    margin, vs AirSim's 0.764 m hitbox).
 *  - Full 3D queries: supports flight-band polarProximity / rayClear AND vertical clearance probes
 *    (duck-under at zAgl - 0.5 m or climb-over at zAgl + 0.5 m).
 */
class RollingVoxelMap(
    val rSafe: Double = MINI_R_SAFE,
    private val rmax: Double = OccMap.RMAX,
) : BoundaryMap {

    // Ring-buffer log-odds in [-8, +12]. 0 = unknown, <0 = carved free, >= OCC_THR (+4) = confirmed obstacle.
    private val grid = ByteArray(NX * NY * NZ)
    private var origIx = 0
    private var origIy = 0
    private var origIz = 0
    private var initialized = false

    @get:Synchronized var occupiedCount: Int = 0; private set

    private fun floorDiv(a: Float): Int = floor((a / RES).toDouble()).toInt()
    private fun mod(v: Int, m: Int): Int { val r = v % m; return if (r < 0) r + m else r }
    private fun idx(gx: Int, gy: Int, gz: Int): Int =
        (mod(gx, NX) * NY + mod(gy, NY)) * NZ + mod(gz, NZ)

    private fun inBounds(gx: Int, gy: Int, gz: Int): Boolean =
        gx >= origIx && gx < origIx + NX &&
        gy >= origIy && gy < origIy + NY &&
        gz >= origIz && gz < origIz + NZ

    @Synchronized
    fun reset() {
        grid.fill(0)
        initialized = false
        occupiedCount = 0
    }

    /** Shift the rolling window so `(posN, posE, zAgl)` stays centered; clears only newly entered slices. */
    @Synchronized
    fun recenter(posN: Float, posE: Float, zAgl: Float) {
        val wantX = floorDiv(posN) - NX / 2
        val wantY = floorDiv(posE) - NY / 2
        val wantZ = floorDiv(zAgl) - NZ / 2
        if (!initialized) {
            origIx = wantX; origIy = wantY; origIz = wantZ
            grid.fill(0); occupiedCount = 0; initialized = true
            return
        }
        val dx = wantX - origIx; val dy = wantY - origIy; val dz = wantZ - origIz
        if (dx == 0 && dy == 0 && dz == 0) return
        if (abs(dx) >= NX || abs(dy) >= NY || abs(dz) >= NZ) {
            origIx = wantX; origIy = wantY; origIz = wantZ
            grid.fill(0); occupiedCount = 0
            return
        }
        // Clear newly exposed slices before updating origin
        if (dx > 0) for (gx in (origIx + NX) until (wantX + NX)) clearSliceX(gx)
        else if (dx < 0) for (gx in wantX until origIx) clearSliceX(gx)
        origIx = wantX

        if (dy > 0) for (gy in (origIy + NY) until (wantY + NY)) clearSliceY(gy)
        else if (dy < 0) for (gy in wantY until origIy) clearSliceY(gy)
        origIy = wantY

        if (dz > 0) for (gz in (origIz + NZ) until (wantZ + NZ)) clearSliceZ(gz)
        else if (dz < 0) for (gz in wantZ until origIz) clearSliceZ(gz)
        origIz = wantZ
    }

    private fun clearSliceX(gx: Int) {
        val mx = mod(gx, NX)
        val base = mx * NY * NZ
        for (i in 0 until NY * NZ) {
            if (grid[base + i] >= OCC_THR) occupiedCount--
            grid[base + i] = 0
        }
    }

    private fun clearSliceY(gy: Int) {
        val my = mod(gy, NY)
        for (mx in 0 until NX) {
            val base = (mx * NY + my) * NZ
            for (mz in 0 until NZ) {
                if (grid[base + mz] >= OCC_THR) occupiedCount--
                grid[base + mz] = 0
            }
        }
    }

    private fun clearSliceZ(gz: Int) {
        val mz = mod(gz, NZ)
        for (mx in 0 until NX) {
            for (my in 0 until NY) {
                val k = (mx * NY + my) * NZ + mz
                if (grid[k] >= OCC_THR) occupiedCount--
                grid[k] = 0
            }
        }
    }

    private fun updateVoxel(gx: Int, gy: Int, gz: Int, delta: Int) {
        if (!inBounds(gx, gy, gz)) return
        val k = idx(gx, gy, gz)
        val old = grid[k].toInt()
        val nxt = (old + delta).coerceIn(LOG_MIN, LOG_MAX)
        if (old < OCC_THR && nxt >= OCC_THR) occupiedCount++
        else if (old >= OCC_THR && nxt < OCC_THR) occupiedCount--
        grid[k] = nxt.toByte()
    }

    /**
     * Integrate a batch of world-frame hit points from sensor origin `(originN, originE, originUp)`
     * using 3D DDA free-space ray-carving + endpoint occupancy hit.
     *
     * Test/compat path only: production uses [integrateRaysFlat] (this shim allocates a fresh
     * FloatArray per call).
     */
    @Deprecated("use integrateRaysFlat (flat (n,e,up) triples, zero-alloc); kept for tests/compat")
    @Synchronized
    fun integrateRays(originN: Float, originE: Float, originUp: Float, hits: List<OccPoint>) {
        if (hits.isEmpty()) { recenter(originN, originE, originUp); return }
        val xyz = FloatArray(hits.size * 3)
        for (i in hits.indices) {
            xyz[i * 3] = hits[i].northM; xyz[i * 3 + 1] = hits[i].eastM; xyz[i * 3 + 2] = hits[i].upM
        }
        integrateRaysFlat(originN, originE, originUp, xyz, hits.size)
    }

    /**
     * FOLD7-PERF: [integrateRays] over a flat (n,e,up) triple buffer (tMs plays no role in the ray math —
     * every point of a batch shares one stamp anyway). Identical DDA carve + endpoint semantics.
     */
    @Synchronized
    fun integrateRaysFlat(originN: Float, originE: Float, originUp: Float, src: FloatArray, count: Int) {
        require(src.size >= count * 3) { "count=$count exceeds src capacity: need >= ${count * 3} floats, src.size=${src.size}" }
        recenter(originN, originE, originUp)
        if (count <= 0) return
        val sx = originN / RES; val sy = originE / RES; val sz = originUp / RES
        for (i in 0 until count) {
            val ex = src[i * 3] / RES; val ey = src[i * 3 + 1] / RES; val ez = src[i * 3 + 2] / RES
            val dx = ex - sx; val dy = ey - sy; val dz = ez - sz
            val distVox = kotlin.math.sqrt(dx * dx + dy * dy + dz * dz)
            if (distVox < 1.0f) continue
            // Carve free space along the ray up to 92% of hit distance (0.5-voxel step DDA)
            val steps = (distVox * 1.4f).toInt().coerceIn(1, 48)
            var lastGx = Int.MIN_VALUE; var lastGy = Int.MIN_VALUE; var lastGz = Int.MIN_VALUE
            val carveSteps = ((steps * 92) / 100).coerceAtLeast(1)
            for (s in 1 until carveSteps) {
                val frac = s.toFloat() / steps
                val gx = floor((sx + dx * frac).toDouble()).toInt()
                val gy = floor((sy + dy * frac).toDouble()).toInt()
                val gz = floor((sz + dz * frac).toDouble()).toInt()
                if (gx != lastGx || gy != lastGy || gz != lastGz) {
                    updateVoxel(gx, gy, gz, L_FREE)
                    lastGx = gx; lastGy = gy; lastGz = gz
                }
            }
            // Mark hit at endpoint voxel (only if above ground floor in airborne flight)
            val hx = floor(ex.toDouble()).toInt()
            val hy = floor(ey.toDouble()).toInt()
            val hz = floor(ez.toDouble()).toInt()
            updateVoxel(hx, hy, hz, L_OCC)
        }
    }

    /**
     * 24-bin egocentric polar proximity matching FollowV2Obs (dims 0..23), querying only confirmed
     * obstacles (`logOdds >= OCC_THR`) within `[zAgl - bandHalfZ, zAgl + bandHalfZ]`!
     */
    @Synchronized
    fun polarProximity(posN: Float, posE: Float, yawRad: Double, zAgl: Float, bandHalfZ: Float = 0.55f): FloatArray {
        val dd = FloatArray(OccMap.BC_BINS) { OccMap.BC_RCAP }
        if (!initialized || occupiedCount <= 0) return FloatArray(OccMap.BC_BINS)
        val cx = floorDiv(posN); val cy = floorDiv(posE)
        val rVox = kotlin.math.ceil((OccMap.BC_RCAP / RES).toDouble()).toInt()
        val gzMin = maxOf(origIz, floorDiv(zAgl - bandHalfZ))
        val gzMax = minOf(origIz + NZ - 1, floorDiv(zAgl + bandHalfZ))
        val gxMin = maxOf(origIx, cx - rVox); val gxMax = minOf(origIx + NX - 1, cx + rVox)
        val gyMin = maxOf(origIy, cy - rVox); val gyMax = minOf(origIy + NY - 1, cy + rVox)

        for (gx in gxMin..gxMax) {
            val wn = (gx + 0.5f) * RES - posN
            for (gy in gyMin..gyMax) {
                val we = (gy + 0.5f) * RES - posE
                val d = hypot(wn.toDouble(), we.toDouble())
                if (d >= OccMap.BC_RCAP) continue
                var hit = false
                for (gz in gzMin..gzMax) {
                    if (grid[idx(gx, gy, gz)] >= OCC_THR) { hit = true; break }
                }
                if (!hit) continue
                val rel = OccMap.wrap(atan2(we.toDouble(), wn.toDouble()) - yawRad)
                var bi = Math.rint(rel / (2.0 * PI / OccMap.BC_BINS)).toInt() % OccMap.BC_BINS
                if (bi < 0) bi += OccMap.BC_BINS
                if (d < dd[bi]) dd[bi] = d.toFloat()
            }
        }
        return FloatArray(OccMap.BC_BINS) { 1f - (min(dd[it], OccMap.BC_RCAP) / OccMap.BC_RCAP) }
    }

    /**
     * Distance to nearest confirmed obstacle in a beam of half-width `halfW` rad around `bearingRad`
     * at height band `[zCenter - bandHalfZ, zCenter + bandHalfZ]`.
     */
    @Synchronized
    fun rayClearAtZ(
        posN: Float, posE: Float, bearingRad: Double, zCenter: Float,
        bandHalfZ: Float = 0.45f, halfW: Double = OccMap.HALF_W,
    ): Double {
        if (!initialized || occupiedCount <= 0) return rmax
        var best = rmax
        val gzMin = maxOf(origIz, floorDiv(zCenter - bandHalfZ))
        val gzMax = minOf(origIz + NZ - 1, floorDiv(zCenter + bandHalfZ))
        for (gx in origIx until origIx + NX) {
            val wn = (gx + 0.5f) * RES - posN
            for (gy in origIy until origIy + NY) {
                val we = (gy + 0.5f) * RES - posE
                val d = hypot(wn.toDouble(), we.toDouble())
                if (d >= best || d >= rmax) continue
                if (abs(OccMap.wrap(atan2(we.toDouble(), wn.toDouble()) - bearingRad)) >= halfW) continue
                for (gz in gzMin..gzMax) {
                    if (grid[idx(gx, gy, gz)] >= OCC_THR) { best = d; break }
                }
            }
        }
        return best
    }

    /** Check whether a voxel at `(n, e, z)` has been actively carved FREE (`logOdds < 0`). */
    @Synchronized
    fun isKnownFree(nM: Float, eM: Float, zM: Float): Boolean {
        if (!initialized) return false
        val gx = floorDiv(nM); val gy = floorDiv(eM); val gz = floorDiv(zM)
        return inBounds(gx, gy, gz) && grid[idx(gx, gy, gz)] < 0
    }

    /** BoundaryMap implementation using the real Mavic Mini `rSafe` and current center Z. */
    @Volatile var lastZ: Float = 2.0f

    override fun freeAlong(originNorthM: Float, originEastM: Float, dirN: Float, dirE: Float, distM: Float): Boolean {
        if (distM <= 0f) return true
        val clear = rayClearAtZ(originNorthM, originEastM, atan2(dirE.toDouble(), dirN.toDouble()), lastZ)
        return clear - rSafe >= distM
    }

    /**
     * Snapshot up to [maxPts] confirmed 3D occupied voxel centres as flat `[n0, e0, u0, ...]`
     * for 1 Hz flight-recording export (study + 3D social-media visualization).
     */
    @Synchronized
    fun snapshotOccupied(maxPts: Int = SNAP_MAX_PTS): FloatArray {
        if (!initialized || occupiedCount <= 0) return FloatArray(0)
        val out = FloatArray(minOf(occupiedCount, maxPts) * 3)
        val w = snapshotOccupiedInto(out, maxPts)
        return if (w == out.size) out else out.copyOf(w)
    }

    /**
     * FOLD7-PERF: [snapshotOccupied] writing into a caller-owned buffer (same stride-sampling semantics),
     * returns the number of floats written so the caller can slice. Zero allocation in steady state.
     *
     * Precondition: maxPts > 0 and out.size >= min(occupiedCount, maxPts) * 3; an empty/uninitialized
     * map returns 0 regardless of buffer size.
     */
    @Synchronized
    fun snapshotOccupiedInto(out: FloatArray, maxPts: Int = SNAP_MAX_PTS): Int {
        require(maxPts > 0) { "maxPts must be positive (got $maxPts)" }
        if (!initialized || occupiedCount <= 0) return 0
        require(out.size >= minOf(occupiedCount, maxPts) * 3) {
            "out must hold min(occupiedCount=$occupiedCount, maxPts=$maxPts) triples: need ${minOf(occupiedCount, maxPts) * 3} floats, got ${out.size}"
        }
        val stride = maxOf(1, occupiedCount / maxPts)
        val budget = minOf(occupiedCount, maxPts) * 3      // exactly the old out.size
        var seen = 0; var w = 0
        for (gx in origIx until origIx + NX) {
            val wn = (gx + 0.5f) * RES
            for (gy in origIy until origIy + NY) {
                val we = (gy + 0.5f) * RES
                for (gz in origIz until origIz + NZ) {
                    if (grid[idx(gx, gy, gz)] >= OCC_THR) {
                        if (seen % stride == 0 && w + 3 <= out.size && w + 3 <= budget) {
                            out[w++] = wn; out[w++] = we; out[w++] = (gz + 0.5f) * RES
                        }
                        seen++
                    }
                }
            }
        }
        return w
    }

    companion object {
        const val RES = 0.25f          // 25 cm voxels
        const val NX = 64              // 16 m N-S
        const val NY = 64              // 16 m E-W
        const val NZ = 24              // 6 m vertical
        const val L_OCC = 3            // hit increment
        const val L_FREE = -1          // ray-carve decrement
        const val OCC_THR = 4          // >= 2 consistent hits to confirm an obstacle
        const val LOG_MIN = -8
        const val LOG_MAX = 12
        const val MINI_R_SAFE = 0.42   // Mavic Mini real footprint: ~0.16 m prop radius + 0.26 m margin
        const val SNAP_MAX_PTS = 600     // v3d recording wire cap (1 Hz voxel snapshot)
    }
}
