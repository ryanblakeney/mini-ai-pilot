package com.ryan.dronerelay

import java.io.File
import kotlin.math.PI
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.ln
import kotlin.math.tan

/**
 * Offline MBTiles for the map page (NAV1 §2, Step D). Pure core:
 * - [xyzToTileXY]: standard Web-Mercator XYZ tile of a lat/lon.
 * - [bboxOf] / [bboxPlan]: every tile covering a bbox at a zoom, HARD-CAPPED at [CAP] refs —
 *   over-cap areas become a deterministic strided subset (the caller logs how many were skipped).
 * - [write]: builds an SQLite MBTiles osmdroid 6.1.18 can serve. VERIFIED against the 6.1.18
 *   bytecode (javap on the shipped AAR): MBTilesFileArchive.getInputStream queries
 *   `tile_column=? and tile_row=? and zoom_level=?` with tile_row = **2^zoom - y - 1** — the
 *   metadata table. So the production path keeps TileRefs in plain XYZ y, but [androidExec].insert
 *   flips the row on the way into the file. The earlier claim that the library reads plain XYZ
 *   y was wrong: files written that way could never be served. Metadata rows are still emitted
 *   for spec tools. The task brief's MBTilesFileProvider does not exist in the 6.1.18 library
 *   (it lives in osmdroid's sample app); MapPage wires the archive provider instead — see
 *   OfflineArchivingProvider / newOfflineTileProvider in MapPage.kt.
 * - The DB sits behind the tiny [SqlExec] interface: a JVM fake verifies every statement and every
 *   insert (no SQLite, no network in unit tests); [androidExec] is the thin production wrapper.
 */
object OfflineTiles {
    const val CAP = 900                      // NAV1 §2 hard cap (OSM tile policy: keep areas small)
    const val TABLE = "tiles"

    data class TileRef(val z: Int, val x: Int, val y: Int)

    /** refs = the (possibly strided) plan actually to download; requested = full grid; skipped = dropped by the cap. */
    data class Plan(val refs: List<TileRef>, val requested: Int, val skipped: Int)

    /** Standard Web-Mercator: x = floor((lon+180)/360 * 2^z), y = Mercator formula, both clamped.
     *  zRaw is coerced to 0..18 first so `1L shl z` can never mask-shift into nonsense. */
    fun xyzToTileXY(lat: Double, lon: Double, zRaw: Int): Pair<Int, Int> {
        val z = zRaw.coerceIn(0, 18)
        val n = 1L shl z
        val x = floor((lon + 180.0) / 360.0 * n).toLong().coerceIn(0L, n - 1).toInt()
        val r = lat.coerceIn(-85.051129, 85.051129) * PI / 180.0
        val y = floor((1.0 - ln(tan(r) + 1.0 / cos(r)) / PI) / 2.0 * n).toLong()
            .coerceIn(0L, n - 1).toInt()
        return Pair(x, y)
    }

    fun bboxOf(latMin: Double, lonMin: Double, latMax: Double, lonMax: Double, zoom: Int): List<TileRef> =
        bboxPlan(latMin, lonMin, latMax, lonMax, zoom).refs

    /**
     * Every tile covering the bbox at the zoom, hard-capped at [CAP] BEFORE materialising: an
     * over-cap grid keeps every ceil(total/CAP)-th entry in iteration order (x-outer, y-inner)
     * plus the bottom-right tile — so a z18 country bbox allocates <= CAP+1 TileRefs, not millions.
     * requested/skipped are Int (existing API): absurd grids saturate requested at Int.MAX_VALUE.
     */
    fun bboxPlan(latMin: Double, lonMin: Double, latMax: Double, lonMax: Double, zoom: Int): Plan {
        val z = zoom.coerceIn(0, 18)
        val (xa, ya) = xyzToTileXY(latMax, lonMin, z)   // top-left
        val (xb, yb) = xyzToTileXY(latMin, lonMax, z)   // bottom-right
        val x0 = minOf(xa, xb); val x1 = maxOf(xa, xb)
        val y0 = minOf(ya, yb); val y1 = maxOf(ya, yb)
        val total = (x1 - x0 + 1L) * (y1 - y0 + 1L)   // Long — a z18 country bbox exceeds Int
        val stride = if (total <= CAP) 1L else ceil(total.toDouble() / CAP).toLong().coerceAtLeast(2L)
        val refs = ArrayList<TileRef>(minOf(total, CAP.toLong()).toInt() + 1)
        var i = 0L
        for (x in x0..x1)
            for (y in y0..y1) {
                if (i % stride == 0L || i == total - 1) refs += TileRef(z, x, y)   // bottom-right ALWAYS kept
                i++
            }
        if (refs.size > CAP) refs.removeAt(refs.size - 2)   // forced corner pushed past CAP
        val requested = if (total > Int.MAX_VALUE) Int.MAX_VALUE else total.toInt()
        return Plan(refs, requested, requested - refs.size)
    }

    /**
     * Hard cap at [CAP], deterministically. Normal case (drop <= n/2): drop every stride-th entry
     * (stride = floor(n/drop)) which lands EXACTLY on CAP (1000 refs -> drop 100 every 10th -> 900).
     * Degenerate huge case (drop > n/2, e.g. a viewport of 4000 tiles): keep every ceil(n/CAP)-th
     * entry in iteration order (x-outer, y-inner) (still spread over the area, still <= CAP, still
     * deterministic).
     */
    fun capped(refs: List<TileRef>): Plan {
        val n = refs.size
        if (n <= CAP) return Plan(refs, n, 0)
        val drop = n - CAP
        return if (drop * 2 <= n) {
            val stride = (n / drop).coerceAtLeast(2)
            val dropped = (1..drop).map { it * stride - 1 }.toMutableList()
            // When stride divides n exactly the last drop WOULD be n-1 and lose the bottom-right
            // corner; shift it to n-2 — collision-free (every earlier drop <= n-1-stride <= n-3).
            if (dropped.last() == n - 1) dropped[dropped.lastIndex] = n - 2
            Plan(refs.filterIndexed { i, _ -> i !in dropped }, n, drop)
        } else {
            val s = ceil(n.toDouble() / CAP).toInt().coerceAtLeast(2)
            val kept = refs.filterIndexed { i, _ -> i % s == 0 }
            Plan(kept, n, n - kept.size)
        }
    }

    /** Every SQL touch goes through here. JVM tests record everything; Android binds blobs. */
    interface SqlExec {
        fun exec(sql: String)
        fun insert(z: Int, x: Int, y: Int, data: ByteArray)
        fun count(): Int
        fun close()
    }

    /** bounds is interpolated into SQL below, so it MUST be exactly four plain numbers. */
    private val BOUNDS_RE = Regex("^-?\\d+(\\.\\d+)?(,-?\\d+(\\.\\d+)?){3}$")

    /** Fresh schema + the spec metadata rows (values the task/MBTiles spec ask for). */
    fun createStatements(bounds: String = "-180.0,-85.0,180.0,85.0"): List<String> {
        require(bounds.matches(BOUNDS_RE)) { "bad bounds: $bounds" }
        return listOf(
            "CREATE TABLE IF NOT EXISTS $TABLE (zoom_level integer, tile_column integer, tile_row integer, tile_data blob)",
            "CREATE TABLE IF NOT EXISTS metadata (name text, value text)",
            "DELETE FROM $TABLE",
            "DELETE FROM metadata",
            "INSERT INTO metadata (name, value) VALUES ('name', 'offline')",
            "INSERT INTO metadata (name, value) VALUES ('type', 'basemap')",
            "INSERT INTO metadata (name, value) VALUES ('version', '1')",
            "INSERT INTO metadata (name, value) VALUES ('format', 'png')",
            "INSERT INTO metadata (name, value) VALUES ('bounds', '$bounds')",
        )
    }

    /** Schema, then fetch+insert each ref. fetch returns null for a failed tile (skipped, counted). */
    fun write(
        exec: SqlExec,
        refs: List<TileRef>,
        fetch: (TileRef) -> ByteArray?,
        bounds: String = "-180.0,-85.0,180.0,85.0",
        onProgress: (Int) -> Unit = {},
    ): Int {
        createStatements(bounds).forEach { exec.exec(it) }
        var written = 0
        for ((i, r) in refs.withIndex()) {
            val bytes = fetch(r)
            if (bytes != null && bytes.isNotEmpty()) { exec.insert(r.z, r.x, r.y, bytes); written++ }
            onProgress(i + 1)
        }
        return written
    }

    fun countTiles(exec: SqlExec): Int = exec.count()

    // ---------------------------------------------------------------- production (Android only — never called from JVM tests)

    /**
     * Thin android.database.sqlite wrapper. The file is created fresh (caller may pre-delete).
     * insert() receives the XYZ y from a TileRef and converts it to the MBTiles-spec TMS row
     * (2^z - y - 1) on the way IN — verified against the 6.1.18 bytecode, MBTilesFileArchive
     * queries `tile_row = 2^zoom - y - 1`, so a file storing plain XYZ y could never be served.
     */
    fun androidExec(dbFile: File): SqlExec {
        val db = android.database.sqlite.SQLiteDatabase.openOrCreateDatabase(dbFile, null)
        return object : SqlExec {
            override fun exec(sql: String) = db.execSQL(sql)
            override fun insert(z: Int, x: Int, y: Int, data: ByteArray) = db.execSQL(
                "INSERT INTO $TABLE (zoom_level, tile_column, tile_row, tile_data) VALUES (?, ?, ?, ?)",
                arrayOf<Any>(z, x, (1L shl z) - y - 1L, data),
            )
            override fun count(): Int {
                val c = db.rawQuery("SELECT COUNT(*) FROM $TABLE", null)
                try { return if (c.moveToFirst()) c.getInt(0) else 0 } finally { c.close() }
            }
            override fun close() = db.close()
        }
    }

    /** Tile count of a finished file (read-only open); throws if the file is not a usable MBTiles. */
    fun countTilesOnDisk(dbFile: File): Int {
        val db = android.database.sqlite.SQLiteDatabase.openDatabase(
            dbFile.absolutePath, null, android.database.sqlite.SQLiteDatabase.OPEN_READONLY)
        try { return countTiles(androidExecCountOnly(db)) } finally { db.close() }
    }

    /** Read-only helper for countTilesOnDisk: the write methods fail fast — this wrapper must
     *  never write, and the underlying DB is opened OPEN_READONLY anyway. */
    private fun androidExecCountOnly(db: android.database.sqlite.SQLiteDatabase) = object : SqlExec {
        override fun exec(sql: String) =
            throw UnsupportedOperationException("count-only wrapper; the DB is opened READ_ONLY")
        override fun insert(z: Int, x: Int, y: Int, data: ByteArray) =
            throw UnsupportedOperationException("count-only wrapper; the DB is opened READ_ONLY")
        override fun count(): Int {
            val c = db.rawQuery("SELECT COUNT(*) FROM $TABLE", null)
            try { return if (c.moveToFirst()) c.getInt(0) else 0 } finally { c.close() }
        }
        override fun close() {}
    }
}
