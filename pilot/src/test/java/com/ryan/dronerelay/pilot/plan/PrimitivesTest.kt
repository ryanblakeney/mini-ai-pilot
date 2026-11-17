package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.max

/** Primitive library: exact size, exact sample count, cell-list rotation, wall rejection. */
class PrimitivesTest {
    private val lib = PrimitiveLibrary(PlanConfig())
    private val cfg = PlanConfig()

    @Test fun libraryIsExactly135Primitives() {
        assertEquals(135, lib.primitives.size)
        assertEquals("indices unique", 135, lib.primitives.map { it.index }.distinct().size)
        assertEquals("specs unique", 135, lib.primitives.map { it.spec }.distinct().size)
    }

    @Test fun everyPrimitiveHas41Samples() {
        for (p in lib.primitives) {
            assertEquals("primitive ${p.index} samples", 41, p.bodyPoints.size)
            assertEquals("primitive ${p.index} vels", 41, p.bodyVels.size)
        }
    }

    @Test fun libraryBuildsWellUnderOneSecond() {
        val t0 = System.nanoTime()
        PrimitiveLibrary(PlanConfig())
        val ms = (System.nanoTime() - t0) / 1_000_000
        println("PrimitivesTest: full library build = $ms ms")
        assertTrue("build took $ms ms, must be well under 1 s", ms < 1000)
    }

    @Test fun rightPrimitiveRotationFollowsYawBin() {
        val spec = PrimitiveSpec(0f, 0.4f, 0f, 0f)
        // world-point sanity: bin 0 (yaw 0, facing north) body-right = east; yaw 90 (east) body-right = south
        val w0 = lib.forYaw(0f).first { it.spec == spec }.worldPoints.last()
        assertTrue("yaw 0 grows east (${w0.east})", w0.east > 0.5f)
        assertEquals("yaw 0 stays on north line", 0f, w0.north, 1e-3f)
        val w90 = lib.forYaw(90f).first { it.spec == spec }.worldPoints.last()
        assertTrue("yaw 90 grows south (${w90.north})", w90.north < -0.5f)
        assertEquals("yaw 90 stays on east line", 0f, w90.east, 1e-3f)

        // the SAME arc rotated by the cell-list bins: bin 0 fans east (dj), bin 6 (90 deg) fans south (di)
        val prim = lib.primitives.first { it.spec == spec }
        val ext0 = extent(prim.cellsPerBin[0])   // [minDi, maxDi, minDj, maxDj]
        assertTrue("bin 0 fans east (max dj ${ext0[3]})", ext0[3] >= 4)
        assertTrue("bin 0 does not fan north (di ${ext0[0]}..${ext0[1]})", abs(ext0[0]) <= 3 && abs(ext0[1]) <= 3)
        val ext6 = extent(prim.cellsPerBin[6])
        assertTrue("bin 6 fans south (min di ${ext6[0]})", ext6[0] <= -4)
        assertTrue("bin 6 does not fan east (dj ${ext6[2]}..${ext6[3]})", abs(ext6[2]) <= 3 && abs(ext6[3]) <= 3)
    }

    @Test fun forYawReturnsOneCandidatePerPrimitiveWithBinCells() {
        val start = RoutePoint(-3f, 0f, -1f)
        val cands = lib.forYaw(0f, start)
        assertEquals(135, cands.size)
        val prim = lib.primitives.first { it.spec == PrimitiveSpec(1.5f, 0f, 0f, 0f) }
        val cand = cands.first { it.index == prim.index }
        assertEquals("rounded-bin cells reused, never re-integrated",
            prim.cellsPerBin[lib.binOf(0f)].toList(), cand.cells.toList())
        assertEquals(-3f, cand.worldPoints.first().north, 1e-6f)
        assertEquals(41, cand.worldPoints.size)
    }

    @Test fun corridorWallDriftPrimitiveIsRejectedByItsCellList() {
        val g = FixtureGrids.corridor()
        val start = RoutePoint(-3f, 0f, -1f)
        val cands = lib.forYaw(0f, start)
        val east = cands.first { it.spec == PrimitiveSpec(0f, 0.4f, 0f, 0f) }
        assertTrue("east-drifting primitive must touch an OCCUPIED wall cell", touchesOccupied(g, east, start))
        val west = cands.first { it.spec == PrimitiveSpec(0f, -0.4f, 0f, 0f) }
        assertTrue("west-drifting primitive must touch an OCCUPIED wall cell", touchesOccupied(g, west, start))
        // the straight-ahead primitive must NOT (so the corridor is flyable)
        val straight = cands.first { it.spec == PrimitiveSpec(1.5f, 0f, 0f, 0f) }
        assertTrue("centred straight primitive stays wall-free", !touchesOccupied(g, straight, start))
    }

    @Test fun wallFreeCandidatesNeverCrossOccupiedInAnyFixture() {
        val cases = listOf(
            Pair(FixtureGrids.corridor(), RoutePoint(-3f, 0f, -1f)),
            Pair(FixtureGrids.wallWithGap(), RoutePoint(0f, 0f, -1f)),
        )
        for ((grid, start) in cases) {
            for (c in lib.forYaw(0f, start)) {
                if (!touchesOccupied(grid, c, start)) {
                    assertNeverCrossesOccupied(c.worldPoints, grid, "candidate #${c.index} ${c.spec}")
                }
            }
        }
    }

    /** True if any cell in the candidate's precomputed inflated list queries OCCUPIED from `start`. */
    private fun touchesOccupied(g: TestGrid, c: PrimitiveCandidate, start: RoutePoint): Boolean {
        val cell = cfg.cell
        val cn = kotlin.math.floor(start.north / cell) * cell + cell / 2f
        val ce = kotlin.math.floor(start.east / cell) * cell + cell / 2f
        val cd = kotlin.math.floor(start.down / cell) * cell + cell / 2f
        var i = 0
        while (i < c.cells.size) {
            if (g.query(cn + c.cells[i] * cell, ce + c.cells[i + 1] * cell, cd + c.cells[i + 2] * cell, 0L) == CellState.OCCUPIED) return true
            i += 3
        }
        return false
    }

    /** (min di, max di, ...) extent helper — returns min over di and max over dj of the flat triples. */
    private fun extent(cells: IntArray): IntArray {
        var minDi = Int.MAX_VALUE; var maxDi = Int.MIN_VALUE
        var minDj = Int.MAX_VALUE; var maxDj = Int.MIN_VALUE
        var i = 0
        while (i < cells.size) {
            minDi = minOf(minDi, cells[i]); maxDi = maxOf(maxDi, cells[i])
            minDj = minOf(minDj, cells[i + 1]); maxDj = maxOf(maxDj, cells[i + 1])
            i += 3
        }
        return intArrayOf(minDi, maxDi, minDj, maxDj)
    }
}
