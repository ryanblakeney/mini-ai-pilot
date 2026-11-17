package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

/**
 * PLAN-3D DIAG (t_bd5a3add): gate-leak repro for the smoke11 seed-5000 violation.
 *
 * The live seed committed a polyline point P=(1.297, 1.719, -4.922) NED that sits 0.612 m from
 * the TRUE 0.12x0.12x5.0 m pole, yet the CrashEnvelope gate at cfg.crashContactM=0.9 let it
 * commit. Question this test answers: is that a GEOMETRY HOLE in CrashEnvelope, or did the grid
 * simply not hold OCCUPIED cells near P at the gate tick?
 *
 * Method: replay the end-of-seed OCC dump (Plan3dEval.writeOccDump format: {"cells":[[n,e,d,1],
 * ...] cell CENTRES, "cell", "t_end"}) into a real RollingGrid exactly the way the map produces
 * them (VoxelKeys.keyOf + updateCell(cfg.lHit) — the inverse of occupancySnapshot/centerOf), set
 * the ring origin at P (the one thing writeOccDump cannot capture: query() is ring-gated), then
 * run CrashEnvelope.pointClear(P, 0.9f) and compare it against an INDEPENDENT per-axis clamped
 * point-to-cell-volume distance computed in this test over the same cells.
 *
 * Honest-coverage note: the dump is the END-of-seed grid state (decay tau 25 s, seed ran 36.9 s),
 * so a cell that was OCCUPIED at the commit tick may have decayed below the cutoff by t_end. The
 * leak-guard assertion below fires (fails the suite) whenever the dumped grid DOES hold an OCC
 * volume within margin of the probe and CrashEnvelope still calls it clear — a true geometry hole.
 * When the dump holds nothing within margin (the smoke11 reality) the guard skips and prints the
 * diagnosis: the gate passed because the grid was empty there, not because the geometry is wrong.
 */
class Plan3dGateLeakReproTest {

    private companion object {
        const val OCC_DUMP = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke11/seed5000.occ.json"
        const val PN = 1.297f; const val PE = 1.719f; const val PD = -4.922f
        const val MARGIN = 0.9f
        const val EPS = 1e-3   // float-arithmetic slack between the test's double math and CrashEnvelope's float math
    }

    private data class Dump(val cells: List<FloatArray>, val tEndMs: Long, val cell: Double)

    /** Parse writeOccDump's JSON without a JSON lib: {"cells":[[n,e,d,1],...], "seed":s, "cell":c, "t_end":t}. */
    private fun loadDump(): Dump {
        val f = File(OCC_DUMP)
        assertTrue("occ dump missing: $OCC_DUMP — smoke11 evidence must exist on disk for this diagnostic", f.isFile)
        val text = f.readText()
        val cellRe = Regex(""""cell"\s*:\s*([0-9.]+)""")
        val tEndRe = Regex(""""t_end"\s*:\s*(\d+)""")
        val cellArrRe = Regex("""\[\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(\d+)\s*]""")
        val cells = cellArrRe.findAll(text).map { m ->
            floatArrayOf(m.groupValues[1].toFloat(), m.groupValues[2].toFloat(), m.groupValues[3].toFloat())
        }.toList()
        assertTrue("occ dump at $OCC_DUMP parsed 0 cells", cells.isNotEmpty())
        val cellSize = cellRe.find(text)!!.groupValues[1].toDouble()
        val tEnd = tEndRe.find(text)!!.groupValues[1].toLong()
        return Dump(cells, tEnd, cellSize)
    }

    /** Distance from point p to the VOLUME of the cell centred at c (per-axis clamp, exact). */
    private fun volDist(p: DoubleArray, c: FloatArray, cell: Double): Double {
        var s = 0.0
        for (i in 0..2) {
            val lo = c[i].toDouble() - cell / 2.0
            val hi = c[i].toDouble() + cell / 2.0
            s += max(max(lo - p[i], p[i] - hi), 0.0) * max(max(lo - p[i], p[i] - hi), 0.0)
        }
        return sqrt(s)
    }

    /** The dump replayed into a real RollingGrid, ring origin at P, all cells OCCUPIED at `now`. */
    private inner class Replay(val grid: RollingGrid, val nowMs: Long, val dump: Dump) {
        val cell = dump.cell
        private val oN = VoxelKeys.cellIndex(grid.cfg, PN)
        private val oE = VoxelKeys.cellIndex(grid.cfg, PE)
        private val oD = VoxelKeys.cellIndex(grid.cfg, PD)
        /** True when a cell centre index survives RollingGrid.query's ring gate from origin P. */
        fun ringValid(c: FloatArray): Boolean =
            abs(VoxelKeys.cellIndex(grid.cfg, c[0]) - oN) <= grid.cfg.ringX / 2 &&
            abs(VoxelKeys.cellIndex(grid.cfg, c[1]) - oE) <= grid.cfg.ringY / 2 &&
            abs(VoxelKeys.cellIndex(grid.cfg, c[2]) - oD) <= grid.cfg.ringZ / 2
        /** Independent min distance from p to any ring-visible dumped OCC cell volume. */
        fun minDistToOcc(p: DoubleArray): Pair<Double, FloatArray?> {
            var best = Double.POSITIVE_INFINITY
            var at: FloatArray? = null
            for (c in dump.cells) {
                if (!ringValid(c)) continue
                val d = volDist(p, c, cell)
                if (d < best) { best = d; at = c }
            }
            return best to at
        }
    }

    private fun replay(): Replay {
        val dump = loadDump()
        assertEquals("dump cell size must match the default GridConfig the gate runs with", 0.25, dump.cell, 1e-9)
        val grid = RollingGrid()   // default GridConfig: cell 0.25
        // query() is ring-gated and UNKNOWN until the first update(); a 1x1 zero-confidence depth
        // frame sets the origin at P and inserts nothing (conf 0 < minConf 0.3 skips every ray).
        grid.update(GridPose(dump.tEndMs, PN, PE, PD, 0f, -30f),
            DepthFrame(dump.tEndMs, 1, 1, 2f, 2f, 0.5f, 0.5f, FloatArray(1) { Float.NaN }, FloatArray(1) { 0f }))
        for (c in dump.cells)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, c[0], c[1], c[2]), grid.cfg.lHit, dump.tEndMs)
        assertEquals("every dumped cell must read OCCUPIED when replayed at t_end", dump.cells.size, grid.occupiedCount(dump.tEndMs))
        return Replay(grid, dump.tEndMs, dump)
    }

    @Test fun violationPointVsDumpedOccSpace() {
        val r = replay()
        val p = doubleArrayOf(PN.toDouble(), PE.toDouble(), PD.toDouble())
        val (minDist, at) = r.minDistToOcc(p)
        val clear = CrashEnvelope.pointClear(r.grid, PN, PE, PD, MARGIN, r.nowMs, r.grid.cfg.cell)
        val polyClear = CrashEnvelope.polylineClear(r.grid, listOf(RoutePoint(PN, PE, PD)), MARGIN, r.nowMs, r.grid.cfg.cell)
        val claimed = r.dump.cells.any { it[0] == 1.875f && it[1] == 1.125f && it[2] == -4.875f }
        println("[gate-leak] dump=$OCC_DUMP cells=${r.dump.cells.size} cell=${r.dump.cell} t_end=${r.nowMs}")
        println("[gate-leak] P=($PN,$PE,$PD) min OCC-volume dist = ${"%.4f".format(minDist)} m at centre ${at?.contentToString()}")
        println("[gate-leak] live-claimed centre [1.88,1.13,-4.88]=(1.875,1.125,-4.875) present in dump: $claimed")
        println("[gate-leak] CrashEnvelope.pointClear(P, margin=$MARGIN) = $clear (polylineClear single-point = $polyClear)")
        assertEquals("polylineClear(single) must equal pointClear", clear, polyClear)

        // CrashEnvelope must agree with the independent volume distance at this margin (exact test,
        // CrashEnvelope.kt's own claim): blocked iff some ring-visible OCC volume is within margin.
        val expectClear = minDist > MARGIN + EPS
        assertTrue(
            "CrashEnvelope disagrees with independent volume distance: pointClear=$clear but minDist=$minDist vs margin=$MARGIN",
            clear == expectClear
        )

        if (minDist > MARGIN) {
            println("[gate-leak] VERDICT: NOT REPRODUCED from the dump — the end-of-seed grid holds NO OCCUPIED cell " +
                "within $MARGIN m of P (nearest volume ${"%.4f".format(minDist)} m). The gate passed because the mapped " +
                "pole volume never came within the margin of P, not because of a geometry hole. The cells the live seed " +
                "printed near the pole ([1.88,1.13,-4.88] etc.) are ABSENT from the end-of-seed dump" +
                (if (!claimed) " (claimed centre verified absent)" else "") +
                " — decay (tau 25 s, seed ran ~37 s) or never-OCCUPIED. True-pole 0.612 m vs mapped-pole >= ${"%.4f".format(minDist)} m " +
                "=> the map MISLOCATED the thin pole ~0.4 m off its true position.")
        }
        // The eval's requested assertion: whenever the replayed grid really does hold an OCC volume
        // within the margin, the gate MUST reject P. If it commits anyway -> geometry hole, test fails.
        assumeTrue("dump holds no OCC volume within $MARGIN m of P (min ${"%.4f".format(minDist)} m) — " +
            "the 'pointClear must be false' assertion is inapplicable; see [gate-leak] VERDICT printout",
            minDist <= MARGIN)
        assertFalse("GEOMETRY HOLE: grid holds an OCC volume ${"%.4f".format(minDist)} m from P (< margin $MARGIN) " +
            "yet CrashEnvelope.pointClear returned clear", clear)
    }

    /**
     * Cross-check CrashEnvelope's distance handling against this test's independent per-axis
     * clamped distance over a 3x3x3 sweep around the pole region at margins 0.4/0.6/0.8/1.0.
     * A contradiction = the gate's clear/blocked verdict disagrees with the computed distance by
     * more than a cell diagonal (0.25*sqrt(3) = 0.433 m). Any hit is printed with its coordinates.
     */
    @Test fun envelopeAgreesWithIndependentDistanceOnPoleSweep() {
        val r = replay()
        val diag = r.cell * sqrt(3.0)
        val ns = doubleArrayOf(1.0, 1.5, 2.0); val es = doubleArrayOf(1.0, 1.5, 2.0); val ds = doubleArrayOf(-5.5, -4.75, -4.0)
        val margins = doubleArrayOf(0.4, 0.6, 0.8, 1.0)
        val contradictions = ArrayList<String>()
        for (n in ns) for (e in es) for (d in ds) {
            val p = doubleArrayOf(n, e, d)
            val (dist, _) = r.minDistToOcc(p)
            val verdicts = margins.map { m ->
                val clear = CrashEnvelope.pointClear(r.grid, n.toFloat(), e.toFloat(), d.toFloat(), m.toFloat(), r.nowMs, r.grid.cfg.cell)
                if (clear && m - dist > diag) {
                    contradictions += "probe($n,$e,$d) margin=$m: pointClear=CLEAR but nearest OCC volume is only ${"%.4f".format(dist)} m (< margin by ${"%.4f".format(m - dist)} > cell diag ${"%.4f".format(diag)})"
                }
                if (!clear && dist - m > diag) {
                    contradictions += "probe($n,$e,$d) margin=$m: pointClear=BLOCKED but nearest OCC volume is ${"%.4f".format(dist)} m (> margin by ${"%.4f".format(dist - m)} > cell diag ${"%.4f".format(diag)})"
                }
                "m$m=${if (clear) "clear" else "BLOCKED"}"
            }
            println("[gate-sweep] probe($n,$e,$d) dist=${"%.4f".format(dist)} " + verdicts.joinToString(" "))
        }
        for (c in contradictions) println("[gate-sweep] CONTRADICTION $c")
        println("[gate-sweep] probes=27 margins=${margins.toList()} cell-diagonal tolerance=${"%.4f".format(diag)} contradictions=${contradictions.size}")
        assertTrue("CrashEnvelope contradicts independent volume distance on ${contradictions.size} probe(s): " +
            contradictions.joinToString(" | "), contradictions.isEmpty())
    }
}
