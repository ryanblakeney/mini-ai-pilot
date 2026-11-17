package com.ryan.dronerelay.pilot.map

import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * A loaded MAP-1 replay fixture: frame poses + raw little-endian float32 depth + intrinsics
 * + optional ground-truth strings from the manifest (see tools/map1/make_fixtures.py).
 */
class Fixture(
    val frames: List<GridPose>,
    val depth: FloatArray,
    val w: Int, val h: Int,
    val fx: Float, val fy: Float, val cx: Float, val cy: Float,
    val gt: Map<String, String>
) {
    /** Frame i as a DepthFrame (the slice is copied so implementations may read it freely). */
    fun depthFrame(i: Int): DepthFrame =
        DepthFrame(frames[i].tMs, w, h, fx, fy, cx, cy, depth.copyOfRange(i * w * h, (i + 1) * w * h))
}

/** Box region of cell CENTRES (half-open upper bounds), used for the audit stats below. */
data class CenterBox(val n0: Float, val n1: Float, val e0: Float, val e1: Float, val d0: Float, val d1: Float)

/** Counts of the three states over every cell centre inside a CenterBox. */
data class StateCounts(val occupied: Int, val free: Int, val unknown: Int, val total: Int)

/**
 * Shared MAP-1 test helpers: fixture loading from test resources + region scans that go
 * through the public MemoryGrid.query only (cell centres on the cfg.cell lattice).
 */
object Map1Fixtures {
    fun loadManifest(name: String): Fixture {
        val cl = Map1Fixtures::class.java.classLoader
        val header = HashMap<String, String>()
        val gt = HashMap<String, String>()
        val frames = ArrayList<GridPose>()
        cl.getResourceAsStream("map1/$name.manifest.tsv").use { ins ->
            requireNotNull(ins) { "missing fixture map1/$name.manifest.tsv on test classpath" }
            ins.bufferedReader().useLines { lines ->
                for (raw in lines) {
                    val line = raw.trim()
                    if (line.isEmpty()) continue
                    if (line.startsWith("#")) {
                        val t = line.drop(1).trim().split(Regex("\\s+"))
                        if (t[0] == "gt" && t.size >= 2) gt[t[1]] = t.drop(2).joinToString(" ")
                        else if (t.size >= 2) header[t[0]] = t[1]
                    } else {
                        val t = line.split(Regex("\\s+"))
                        frames.add(GridPose(t[0].toLong(), t[1].toFloat(), t[2].toFloat(), t[3].toFloat(), t[4].toFloat(), t[5].toFloat()))
                    }
                }
            }
        }
        val w = header.getValue("w").toFloat().toInt()
        val h = header.getValue("h").toFloat().toInt()
        val fx = header.getValue("fx").toFloat()
        val fy = header.getValue("fy").toFloat()
        val cx = header.getValue("cx").toFloat()
        val cy = header.getValue("cy").toFloat()
        val framesN = header.getValue("frames").toInt()
        require(frames.size == framesN) { "$name: ${frames.size} pose lines but header says frames=$framesN" }
        val depth = cl.getResourceAsStream("map1/" + header.getValue("depth")).use { ins ->
            requireNotNull(ins) { "missing depth file map1/${header.getValue("depth")}" }
            val bytes = ins.readBytes()
            require(bytes.size == framesN * w * h * 4) { "$name: depth ${bytes.size} B != ${framesN * w * h * 4} B" }
            val buf = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer()
            FloatArray(buf.remaining()).also { buf.get(it) }
        }
        return Fixture(frames, depth, w, h, fx, fy, cx, cy, gt)
    }

    fun loadSynthetic(): Fixture = loadManifest("synthetic")
    fun loadM2Replay(): Fixture = loadManifest("m2_replay")

    /** Cell-centre coordinates on the cfg.cell lattice inside [lo, hi) — centres are (i + 0.5) * cell. */
    fun centersIn(cfg: GridConfig, lo: Float, hi: Float): List<Float> {
        val out = ArrayList<Float>()
        var i = Math.floor(((lo - 0.5f * cfg.cell) / cfg.cell).toDouble()).toInt()
        while (true) {
            val c = (i + 0.5f) * cfg.cell
            if (c >= hi) break
            if (c >= lo) out.add(c)
            i++
        }
        return out
    }

    /** Query every cell centre inside [box] through grid.query and tally the states. */
    fun countStates(grid: MemoryGrid, box: CenterBox, nowMs: Long): StateCounts {
        val cfg = grid.cfg
        var occ = 0; var free = 0; var unk = 0
        forEachCellInBox(grid, box, nowMs) { s, _, _, _ ->
            when (s) {
                CellState.OCCUPIED -> occ++
                CellState.FREE -> free++
                CellState.UNKNOWN -> unk++
            }
        }
        return StateCounts(occ, free, unk, occ + free + unk)
    }

    /** Visit every cell centre inside [box] (via [centersIn]) and call fn with its state + coords. */
    fun forEachCellInBox(grid: MemoryGrid, box: CenterBox, nowMs: Long, fn: (CellState, Float, Float, Float) -> Unit) {
        val cfg = grid.cfg
        for (n in centersIn(cfg, box.n0, box.n1))
            for (e in centersIn(cfg, box.e0, box.e1))
                for (d in centersIn(cfg, box.d0, box.d1))
                    fn(grid.query(n, e, d, nowMs), n, e, d)
    }

    /** Euclidean point-to-AABB distance (0 inside), for "off a real surface" audits. */
    fun distToBox(n: Float, e: Float, d: Float, box: DoubleArray): Double {
        fun axis(v: Float, lo: Double, hi: Double): Double = when {
            v < lo -> lo - v
            v > hi -> v - hi
            else -> 0.0
        }
        val a = axis(n, box[0], box[1]); val b = axis(e, box[2], box[3]); val c = axis(d, box[4], box[5])
        return Math.sqrt(a * a + b * b + c * c)
    }

    /** Synthetic scene AABBs (n0,n1,e0,e1,down0,down1) — must match tools/map1/make_fixtures.py. */
    val SYNTHETIC_BOXES = listOf(
        doubleArrayOf(-10.0, 14.0, -10.0, 14.0, 0.0, 0.3),   // floor
        doubleArrayOf(6.0, 6.3, -8.0, 8.0, -3.0, 0.0),       // north wall
        doubleArrayOf(-8.0, 8.0, 10.0, 10.3, -3.0, 0.0),     // east wall
        doubleArrayOf(3.0, 3.5, 2.0, 2.5, -1.0, 0.0)         // box
    )
}
