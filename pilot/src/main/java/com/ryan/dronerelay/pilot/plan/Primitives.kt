package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import kotlin.math.ceil
import kotlin.math.floor

/**
 * PLAN-3Da Layer-2 motion primitives (PLAN3DA_DECISIONS_20261116).
 *
 * The library is fwdSpeeds x rightSpeeds x downRates x yawRates = 135 constant-acceleration
 * velocity arcs. Body velocity starts at 0 and ramps toward the spec target at the accel caps
 * (horizAccelCap / vertAccelCap m/s^2); body-frame position is integrated from 0 at dtS steps
 * over horizonS -> 41 samples. Everything is precomputed at library build time; the runtime
 * collision check is `start cell + offset, query grid` — NEVER a re-integration.
 *
 * Cell-list convention (locked): per (primitive, 24 yaw bins of 15 deg) a de-duplicated flat
 * list of cell index OFFSETS (relative fine-cell indices) for every 0.25 m cell whose CENTRE
 * lies within pathMargin (0.5 m) of some rotated path sample. Offsets are measured from the
 * START CELL CENTRE (the swept path is treated as if it started at its cell centre — the same
 * approximation the runtime query uses, so build and check are consistent).
 */

/** The velocity target of one primitive (body frame m/s, yaw rate deg/s clockwise). */
data class PrimitiveSpec(val fwd: Float, val right: Float, val down: Float, val yawRate: Float)

/** One library primitive: spec + precomputed body-frame arc + per-yaw-bin inflated cell offsets. */
class Primitive(
    val index: Int,
    val spec: PrimitiveSpec,
    /** body-frame position offsets from the start: [fwd, right, down] per sample (41 samples) */
    val bodyPoints: List<FloatArray>,
    /** body-frame velocity at each sample (same length) */
    val bodyVels: List<FloatArray>,
    /** per yaw bin (cfg.yawBins of them): flat triples of cell index offsets */
    val cellsPerBin: List<IntArray>,
)

/** One ready-to-score candidate for one planning cycle, generated from a pose. */
class PrimitiveCandidate(
    val index: Int,
    val spec: PrimitiveSpec,
    /** full-horizon world points integrated from the given pose with the TRUE yaw */
    val worldPoints: List<RoutePoint>,
    /** precomputed cell index offsets for the rounded 15 deg yaw bin (flat triples) */
    val cells: IntArray,
)

class PrimitiveLibrary(val cfg: PlanConfig = PlanConfig()) {
    val primitives: List<Primitive>

    init {
        val samples = (cfg.horizonS / cfg.dtS).toInt() + 1   // 41 samples incl. t = 0
        val list = ArrayList<Primitive>(cfg.fwdSpeeds.size * cfg.rightSpeeds.size * cfg.downRates.size * cfg.yawRates.size)
        var idx = 0
        for (f in cfg.fwdSpeeds) for (r in cfg.rightSpeeds) for (d in cfg.downRates) for (y in cfg.yawRates) {
            val spec = PrimitiveSpec(f, r, d, y)
            val pts = ArrayList<FloatArray>(samples)
            val vels = ArrayList<FloatArray>(samples)
            var pf = 0f; var pr = 0f; var pd = 0f
            var vf = 0f; var vr = 0f; var vd = 0f
            pts.add(floatArrayOf(0f, 0f, 0f)); vels.add(floatArrayOf(0f, 0f, 0f))
            val maxDvH = cfg.horizAccelCap * cfg.dtS
            val maxDvV = cfg.vertAccelCap * cfg.dtS
            for (i in 1 until samples) {
                vf += clampDelta(f - vf, maxDvH)
                vr += clampDelta(r - vr, maxDvH)
                vd += clampDelta(d - vd, maxDvV)
                pf += vf * cfg.dtS; pr += vr * cfg.dtS; pd += vd * cfg.dtS
                pts.add(floatArrayOf(pf, pr, pd))
                vels.add(floatArrayOf(vf, vr, vd))
            }
            val bins = ArrayList<IntArray>(cfg.yawBins)
            for (b in 0 until cfg.yawBins) bins.add(cellOffsets(pts, b * cfg.yawBinDeg))
            list.add(Primitive(idx++, spec, pts, vels, bins))
        }
        primitives = list
    }

    /** Round any yaw to the nearest 15 deg bin (0 .. yawBins-1), wrapping at 360 deg. */
    fun binOf(yawDeg: Float): Int {
        val norm = (yawDeg - 360.0 * floor(yawDeg / 360.0)) / cfg.yawBinDeg   // normalize BEFORE rounding
        return Math.round(norm).toInt() % cfg.yawBins                          // 359.9 deg rounds up into bin 0
    }

    /**
     * One candidate per primitive for this yaw: world points integrated from `origin` with the
     * TRUE yaw (for scoring/logging), cell offsets taken from the rounded bin's precomputed list.
     */
    fun forYaw(yawDeg: Float, origin: RoutePoint = RoutePoint(0f, 0f, 0f)): List<PrimitiveCandidate> {
        val bin = binOf(yawDeg)
        return primitives.map { p ->
            val wp = ArrayList<RoutePoint>(p.bodyPoints.size)
            for (bp in p.bodyPoints) {
                val (dn, de) = Geo.bodyToNe(bp[0], bp[1], yawDeg)
                wp.add(RoutePoint(origin.north + dn, origin.east + de, origin.down + bp[2]))
            }
            PrimitiveCandidate(p.index, p.spec, wp, p.cellsPerBin[bin])
        }
    }

    /** Every cell whose centre lies within pathMargin of some sample of the arc rotated by binYaw. */
    private fun cellOffsets(bodyPoints: List<FloatArray>, binYawDeg: Float): IntArray {
        val seen = LinkedHashSet<Long>()
        val m = cfg.pathMargin
        val c = cfg.cell
        for (bp in bodyPoints) {
            val (dn, de) = Geo.bodyToNe(bp[0], bp[1], binYawDeg)
            val dd = bp[2]
            val i0 = ceil((dn - m) / c).toInt(); val i1 = floor((dn + m) / c).toInt()
            val j0 = ceil((de - m) / c).toInt(); val j1 = floor((de + m) / c).toInt()
            val k0 = ceil((dd - m) / c).toInt(); val k1 = floor((dd + m) / c).toInt()
            var i = i0
            while (i <= i1) {
                var j = j0
                while (j <= j1) {
                    var k = k0
                    while (k <= k1) {
                        val zn = i * c - dn; val ze = j * c - de; val zd = k * c - dd
                        if (zn * zn + ze * ze + zd * zd <= m * m + 1e-6f) {
                            // 10 bits per axis, bias 512 — offset range +/-512 cells (128 m), no overflow
                            seen.add(((i + 512).toLong() shl 20) or ((j + 512).toLong() shl 10) or (k + 512).toLong())
                        }
                        k++
                    }
                    j++
                }
                i++
            }
        }
        val out = IntArray(seen.size * 3)
        var x = 0
        for (code in seen) {
            out[x++] = ((code shr 20).toInt() and 1023) - 512
            out[x++] = ((code shr 10).toInt() and 1023) - 512
            out[x++] = (code.toInt() and 1023) - 512
        }
        return out
    }

    private fun clampDelta(d: Float, cap: Float): Float = if (d > cap) cap else if (d < -cap) -cap else d

    companion object {
        /** Build lazily once per distinct config and reuse (libraries are immutable). */
        @Volatile private var cached: PrimitiveLibrary? = null

        fun shared(cfg: PlanConfig = PlanConfig()): PrimitiveLibrary {
            val hit = cached
            if (hit != null && hit.cfg == cfg) return hit
            return PrimitiveLibrary(cfg).also { cached = it }
        }
    }
}
