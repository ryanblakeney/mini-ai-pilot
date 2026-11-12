package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * Pure JVM tests for OfflineTiles (NAV1 Step D): Web-Mercator math, the hard 900-tile cap with a
 * deterministic strided subset, and the MBTiles writer driven through a fake SqlExec — every SQL
 * statement and every insert (z/x/y pass-through + blob bytes intact) is asserted without SQLite
 * or network. countTiles goes through the fake too.
 */
class OfflineTilesTest {

    private data class Ins(val z: Int, val x: Int, val y: Int, val data: ByteArray) {
        override fun equals(other: Any?) = other is Ins && z == other.z && x == other.x && y == other.y &&
            data.contentEquals(other.data)
        override fun hashCode() = (z * 31 + x) * 31 + y
    }

    private class FakeExec : OfflineTiles.SqlExec {
        val sql = mutableListOf<String>()
        val inserts = mutableListOf<Ins>()
        var countResult = 0
        var closed = false
        override fun exec(s: String) { sql += s }
        override fun insert(z: Int, x: Int, y: Int, data: ByteArray) { inserts += Ins(z, x, y, data) }
        override fun count() = countResult
        override fun close() { closed = true }
    }

    // ---------------------------------------------------------------- web-mercator math

    @Test fun xyzKnownValues() {
        assertEquals(Pair(1, 1), OfflineTiles.xyzToTileXY(0.0, 0.0, 1))            // origin tile
        assertEquals(Pair(0, 1), OfflineTiles.xyzToTileXY(0.0, -180.0, 1))         // dateline edge
        assertEquals(Pair(0, 0), OfflineTiles.xyzToTileXY(85.0, -180.0, 1))        // north, clamped
        assertEquals(Pair(16384, 16384), OfflineTiles.xyzToTileXY(0.0, 0.0, 15))   // z15 origin
        assertEquals(Pair(0, 0), OfflineTiles.xyzToTileXY(0.0, 0.0, 0))            // z0 = single tile
    }

    @Test fun bboxKnownGeometryAtZoom15() {
        // a small field-area bbox: expected tile span computed independently from the corner tiles
        val latMin = 30.5000; val latMax = 30.5200; val lonMin = -90.9500; val lonMax = -90.9200
        val (xa, yTop) = OfflineTiles.xyzToTileXY(latMax, lonMin, 15)   // top-left
        val (xb, yBot) = OfflineTiles.xyzToTileXY(latMin, lonMax, 15)   // bottom-right
        val expected = (xb - xa + 1) * (yBot - yTop + 1)
        val refs = OfflineTiles.bboxOf(latMin, lonMin, latMax, lonMax, 15)
        assertEquals(expected, refs.size)
        assertTrue("within the CAP", refs.size <= OfflineTiles.CAP)
        assertEquals("z on every ref", 15, refs.first().z)
        assertTrue("top-left tile present", OfflineTiles.TileRef(15, xa, yTop) in refs)
        assertTrue("bottom-right tile present", OfflineTiles.TileRef(15, xb, yBot) in refs)
    }

    // ---------------------------------------------------------------- cap + stride

    private fun synthetic(n: Int) = (0 until n).map { OfflineTiles.TileRef(15, it % 64, it / 64) }

    @Test fun capAtExactlyNineHundred() {
        val plan = OfflineTiles.capped(synthetic(1000))
        assertEquals(1000, plan.requested)
        assertEquals(900, plan.refs.size)          // 1000 -> drop every 10th (100) -> exactly 900
        assertEquals(100, plan.skipped)
    }

    @Test fun capIsDeterministicAndSubset() {
        val a = OfflineTiles.capped(synthetic(1000)).refs
        val b = OfflineTiles.capped(synthetic(1000)).refs
        assertEquals(a, b)                          // same input -> identical subset
        val all = synthetic(1000)
        assertTrue("strict subset preserving order", a.all { it in all } && a.size < all.size)
    }

    @Test fun noCapUnderLimit() {
        val plan = OfflineTiles.capped(synthetic(900))
        assertEquals(900, plan.refs.size); assertEquals(0, plan.skipped)
    }

    @Test fun hugeAreaStillCapped() {
        val plan = OfflineTiles.capped(synthetic(4000))   // degenerate branch (drop > n/2)
        assertTrue("hard cap", plan.refs.size <= OfflineTiles.CAP)
        assertEquals(4000, plan.requested)
        assertEquals(plan.requested - plan.refs.size, plan.skipped)
    }

    // ---------------------------------------------------------------- writer through the fake

    @Test fun writerEmitsSchemaMetadataAndInserts() {
        val fake = FakeExec()
        val refs = listOf(OfflineTiles.TileRef(15, 101, 102), OfflineTiles.TileRef(15, 101, 103))
        val progress = mutableListOf<Int>()
        val written = OfflineTiles.write(fake, refs, bounds = "1.0,2.0,3.0,4.0",
            fetch = { if (it.y == 102) byteArrayOf(9, 8, 7) else null },   // one failed fetch
            onProgress = { progress += it })
        assertEquals("failed fetch skipped", 1, written)
        assertEquals(listOf(1, 2), progress)
        // z/x/y pass through untouched and the blob bytes are intact
        assertEquals(listOf(Ins(15, 101, 102, byteArrayOf(9, 8, 7))), fake.inserts)
        // schema + metadata statements
        assertTrue(fake.sql.any { it.contains("CREATE TABLE IF NOT EXISTS tiles") && it.contains("tile_data blob") })
        assertTrue(fake.sql.any { it.contains("CREATE TABLE IF NOT EXISTS metadata") })
        assertTrue(fake.sql.any { it.contains("INSERT INTO metadata") && it.contains("'format', 'png'") })
        assertTrue(fake.sql.any { it.contains("'type', 'basemap'") })
        assertTrue(fake.sql.any { it.contains("'version', '1'") })
        assertTrue(fake.sql.any { it.contains("'bounds', '1.0,2.0,3.0,4.0'") })
    }

    @Test fun countTilesThroughTheFake() {
        val fake = FakeExec().apply { countResult = 42 }
        assertEquals(42, OfflineTiles.countTiles(fake))
    }

    // ---------------------------------------------------------------- review-fix regressions

    @Test fun xyzZoomClamped() {
        // z is coerced to 0..18 before the shift (public API guard: 1L shl z can never mask-shift)
        assertEquals(OfflineTiles.xyzToTileXY(0.0, 0.0, 18), OfflineTiles.xyzToTileXY(0.0, 0.0, 25))
        assertEquals(Pair(0, 0), OfflineTiles.xyzToTileXY(0.0, 0.0, -3))
    }

    @Test fun bboxPlanHugeBboxNoMaterialization() {
        // a z14 region grid far exceeds CAP; the plan must be sized BEFORE materialising and
        // keep BOTH corner tiles (top-left first, bottom-right last)
        val plan = OfflineTiles.bboxPlan(40.0, -10.0, 50.0, 30.0, 14)
        assertTrue("hard cap", plan.refs.size <= OfflineTiles.CAP)
        assertTrue("grid really exceeded the cap", plan.requested > OfflineTiles.CAP)
        val (xa, ya) = OfflineTiles.xyzToTileXY(50.0, -10.0, 14)   // top-left (same recipe as bboxKnownGeometryAtZoom15)
        val (xb, yb) = OfflineTiles.xyzToTileXY(40.0, 30.0, 14)    // bottom-right
        assertEquals(OfflineTiles.TileRef(14, xa, ya), plan.refs.first())
        assertEquals(OfflineTiles.TileRef(14, xb, yb), plan.refs.last())
    }

    @Test fun cappedKeepsLastRef() {
        // stride-divides-n case: the old drop set hit n-1 and lost the bottom-right corner
        val all = synthetic(1000)
        val plan = OfflineTiles.capped(all)
        assertEquals(900, plan.refs.size)
        assertEquals("bottom-right corner survives the stride", all.last(), plan.refs.last())
    }

    @Test fun boundsValidated() {
        OfflineTiles.createStatements("1.0,2.0,3.0,4.0")   // a plain number quadruple is fine
        assertThrows(IllegalArgumentException::class.java) {
            OfflineTiles.createStatements("1.0,2.0,3.0,4.0') ; DROP TABLE tiles;--")
        }
    }

    @Test fun boundsFormattedSixDecimalsPassGate() {
        // inputs that Double.toString renders in exponential notation (|v| < 1e-3 near the
        // Greenwich meridian / equator) are normalised by %.6f and must pass BOUNDS_RE
        OfflineTiles.createStatements(
            String.format(java.util.Locale.US, "%.6f,%.6f,%.6f,%.6f", -0.0001234, 0.0, 0.0000001, 0.0001)
        )
    }
}
