package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * IMIT-2b: the student's two grid-derived views — the 45-column HFOV scan and the 72-bin polar
 * memory view — built from what the LIVE map produces (speckle-filtered occupied cells), not from
 * new geometry. Pure JVM: no Android, no ONNX; both views stay well under 5 ms on the JVM.
 *
 * Same twin constants as planner2.py (IMIT-2 truth): NR=45 columns over HFOV=67 deg out to
 * RMAX=8 m, NB=72 polar bins, R_SAFE=1.05 m blocking radius, polar radius 6 m.
 *
 * Honest deviations from the twin (docs/IMIT2B_OBS_MAPPING.md): the twin marches analytic rays
 * against exact boxes; here the scan marches 0.05 m steps over the live grid and reads a hit when
 * the sampled point falls in an occupied cell. UNKNOWN cells read FREE/far here on purpose — that
 * is exactly the twin's memory-map semantics (its memory only ever contained confirmed hits);
 * safety is the gate's job, not the scan's.
 */
object StudentScan {
    const val NR = 45                          // camera columns (planner2.NR)
    const val NB = 72                          // polar bins (planner2.NB)
    const val HFOV = 67.0 * Math.PI / 180.0   // 67 deg (planner2.HFOV, D2 parity)
    const val RMAX = 8.0                       // scan range m (planner2.RMAX)
    const val R_SAFE = 1.05                    // blocking radius m (planner2.R_SAFE = CONTACT 0.65 + 0.40)
    const val POLAR_MAX_M = 6.0                // free_of ignores points at >= 6 m (planner2.Planner.free_of `near`)
    const val BAND_HALF_M = 0.5f               // vertical band around the drone, same as ShadowPlanner.clearanceAhead
    const val MARCH_START_M = 0.1
    const val MARCH_STEP_M = 0.05
    const val DEFAULT_BIN_M = 99f              // free_of default (twin: reads 99 beyond RMAX)

    /** The 45 column centre angles (radians, NED clockwise-from-north): psi_k = yaw - HFOV/2 + k*HFOV/44. */
    fun columnAngles(yawRad: Double): DoubleArray =
        DoubleArray(NR) { k -> yawRad - HFOV / 2.0 + k * (HFOV / (NR - 1)) }

    /** Wrap to (-pi, pi]; mirrors python `(a + pi) % (2*pi) - pi` (python's % keeps the divisor's sign). */
    fun wrap(a: Double): Double {
        var r = (a + Math.PI) % (2.0 * Math.PI)
        if (r < 0) r += 2.0 * Math.PI
        return r - Math.PI
    }

    /** Speckle-filtered occupied keys (minNeighbours=1) as a set — build ONCE per plan cycle, reuse for scan + polar. */
    fun occKeys(grid: GridView, nowMs: Long): HashSet<Long> {
        val rg = grid as? RollingGrid ?: return HashSet(0)
        val arr = rg.occupiedKeys(nowMs, 1)
        return arr.toCollection(HashSet(arr.size * 2))
    }

    /** (n,e) cell-index pair packed into a Long (vertical axis handled via the band filter). */
    private fun nePair(nIdx: Int, eIdx: Int): Long = (nIdx.toLong() shl 32) or (eIdx.toLong() and 0xFFFFFFFFL)

    /** Occupied cells in the drone's vertical band (+-0.5 m around its down), as (n,e) cell-index pairs. */
    private fun bandPairs(grid: GridView, keys: Set<Long>, down: Float): HashSet<Long> {
        val cell = grid.cfg.cell
        val out = HashSet<Long>(keys.size * 2)
        for (k in keys) {
            if (abs((VoxelKeys.idxD(k) + 0.5f) * cell - down) > BAND_HALF_M) continue
            out.add(nePair(VoxelKeys.idxN(k), VoxelKeys.idxE(k)))
        }
        return out
    }

    /**
     * The 45-column scan: march d = 0.1..8.0 m in 0.05 m steps from (n,e) along each column; the
     * nearest occupied cell in the band hit -> clip(d,0,8)/8; no hit -> 1.0 (twin: reads 99 beyond
     * RMAX). Values are already the normalised scan features StudentViewObs.publish() expects.
     */
    fun scan(grid: GridView, keys: Set<Long>, n: Float, e: Float, down: Float, yawRad: Double): FloatArray {
        val out = FloatArray(NR) { 1.0f }
        val band = bandPairs(grid, keys, down)
        if (band.isEmpty()) return out
        val cell = grid.cfg.cell
        val ang = columnAngles(yawRad)
        for (col in 0 until NR) {
            val cs = cos(ang[col]); val sn = sin(ang[col])
            var i = 0
            while (true) {
                val d = MARCH_START_M + i * MARCH_STEP_M
                if (d > RMAX) break
                val ci = floor((n + d * cs) / cell).toInt()
                val cj = floor((e + d * sn) / cell).toInt()
                if (band.contains(nePair(ci, cj))) { out[col] = (min(d, RMAX) / RMAX).toFloat(); break }
                i++
            }
        }
        return out
    }

    /**
     * The 72-bin polar memory view from the live grid: points = banded occupied cell centres within
     * 6 m of (n,e); free_of + rotation exactly mirror planner2.Planner.free_of + StudentView's roll
     * (index 0 = straight ahead; feature min(blockDist, 6)/6, clear -> 1.0).
     */
    fun polar(grid: GridView, keys: Set<Long>, n: Float, e: Float, down: Float, yawRad: Double): FloatArray {
        val cell = grid.cfg.cell
        val dn = ArrayList<Double>(); val de = ArrayList<Double>()
        for (k in keys) {
            if (abs((VoxelKeys.idxD(k) + 0.5f) * cell - down) > BAND_HALF_M) continue
            val pn = ((VoxelKeys.idxN(k) + 0.5f) * cell - n).toDouble()
            val pe = ((VoxelKeys.idxE(k) + 0.5f) * cell - e).toDouble()
            if (hypot(pn, pe) >= POLAR_MAX_M) continue
            dn.add(pn); de.add(pe)
        }
        return toBodyFeature(freeOf(dn, de), yawRad)
    }

    /**
     * Mirror of planner2.Planner.free_of: world-frame bins (bin i centre = -pi + i*2pi/72), value =
     * nearest blocking distance in m (default 99). A point at (d, b) blocks every bin whose centre
     * is within half = asin(min(1, R_SAFE/max(d,1e-3))) of b, at distance d*cos(half) (0 when
     * d <= R_SAFE). Points at >= 6 m are ignored (`near` filter), same as the twin.
     */
    fun freeOf(pn: List<Double>, pe: List<Double>): FloatArray {
        val free = FloatArray(NB) { DEFAULT_BIN_M }
        for (i in pn.indices) {
            val di = hypot(pn[i], pe[i])
            if (di >= POLAR_MAX_M) continue
            val bi = Math.atan2(pe[i], pn[i])
            val half = asin(min(1.0, R_SAFE / max(di, 1e-3)))
            val along = if (di > R_SAFE) di * cos(half) else 0.0
            val f = along.toFloat()
            for (b in 0 until NB) if (abs(wrap(-Math.PI + b * (2.0 * Math.PI / NB) - bi)) <= half) { if (f < free[b]) free[b] = f }
        }
        return free
    }

    /** Rotate world bins into the body frame (index 0 = straight ahead) and normalise min(bin, 6)/6. */
    fun toBodyFeature(free: FloatArray, yawRad: Double): FloatArray {
        // python: int(round((yaw + pi) / (2*pi) * NB)) % NB — round() is half-to-even -> Math.rint; python % is non-negative.
        val k0 = ((Math.rint((yawRad + Math.PI) / (2.0 * Math.PI) * NB).toInt() % NB) + NB) % NB
        return FloatArray(NB) { min(free[(it + k0) % NB], 6f) / 6f }
    }
}
