package com.ryan.dronerelay.world

import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedReader
import java.io.File
import java.io.Reader

/** fpvlog/1 header line (line 0). `cam` is kept raw — only V2 viewers need the intrinsics. */
class FpvlogHeader(
    val v: Int,
    val name: String?,
    val t0: Double,
    val world: String?,
    val cell: Double,
    val cam: JSONObject?
)

/**
 * Streaming reader for `.fpvlog.jsonl` (SPEC_fpvlog.md). One JSON object per line;
 * unknown `rec` values and unknown keys are ignored per the spec's versioning rule —
 * we only ever read keys we know and skip unparsable lines. JSON style matches
 * Recorder.kt: org.json, no serialisation framework.
 */
object FpvlogReader {

    fun read(file: File, onFrame: (WorldSnapshot) -> Unit): FpvlogHeader? =
        file.bufferedReader().use { read(it, onFrame) }

    /** @return the header, or null when the log has none (frames still stream with default cell). */
    fun read(reader: Reader, onFrame: (WorldSnapshot) -> Unit): FpvlogHeader? {
        val br: BufferedReader = if (reader is BufferedReader) reader else reader.buffered()
        var header: FpvlogHeader? = null
        for (line in br.lineSequence()) {
            val s = line.trim()
            if (s.isEmpty()) continue
            val o = try { JSONObject(s) } catch (_: Exception) { continue }
            when (o.optString("rec")) {
                "hdr" -> if (header == null) header = parseHeader(o)
                "f" -> onFrame(parseFrame(o, header?.cell ?: 0.2))
                else -> {} // unknown rec: ignore (spec rule)
            }
        }
        return header
    }

    private fun parseHeader(o: JSONObject): FpvlogHeader = FpvlogHeader(
        v = o.optInt("v", 1),
        name = if (o.has("name")) o.optString("name") else null,
        t0 = o.optDouble("t0", 0.0),
        world = if (o.has("world")) o.optString("world") else null,
        cell = o.optDouble("cell", 0.2),
        cam = o.optJSONObject("cam")
    )

    private fun parseFrame(o: JSONObject, defaultCell: Double): WorldSnapshot {
        val seq = o.optInt("seq", -1)
        val tMs = Math.round(o.optDouble("t", 0.0) * 1000.0)

        val pos = doubleArrayOf(0.0, 0.0, 0.0)
        val quat = doubleArrayOf(1.0, 0.0, 0.0, 0.0)
        o.optJSONObject("pose")?.let { p ->
            p.optJSONArray("p")?.let { xyz(it, pos) }
            p.optJSONArray("q")?.let { if (it.length() >= 4) for (i in 0 until 4) quat[i] = it.getDouble(i) }
        }

        val voxels = o.optJSONObject("vox")?.let { v ->
            Voxels(
                occ = triples(v.optJSONArray("i")),
                free = triples(v.optJSONArray("f")),
                unknown = triples(v.optJSONArray("u")),
                origin = doubleArrayOf(0.0, 0.0, 0.0).also { xyzOrNull(v.optJSONArray("o"))?.let { o3 -> it[0] = o3[0]; it[1] = o3[1]; it[2] = o3[2] } },
                cell = v.optDouble("cell", defaultCell)
            )
        } ?: Voxels(IntArray(0), IntArray(0), IntArray(0), doubleArrayOf(0.0, 0.0, 0.0), defaultCell)

        val paths = o.optJSONObject("paths")?.let { p ->
            Paths(
                candidates = p.optJSONArray("c")?.let { c -> (0 until c.length()).map { polyline(c.optJSONArray(it)) ?: emptyList() } } ?: emptyList(),
                chosen = polyline(p.optJSONArray("ch")),
                backup = polyline(p.optJSONArray("bk"))
            )
        }

        return WorldSnapshot(
            seq = seq,
            tMs = tMs,
            pose = Pose(pos, quat),
            voxels = voxels,
            paths = paths,
            tgt = xyzOrNull(o.optJSONArray("tgt")),
            tag = if (o.has("tag")) o.optString("tag") else null
        )
    }

    private fun xyz(a: JSONArray, out: DoubleArray) {
        for (i in 0 until 3) if (i < a.length()) out[i] = a.getDouble(i)
    }

    private fun xyzOrNull(a: JSONArray?): DoubleArray? =
        if (a == null || a.length() < 3) null else doubleArrayOf(a.getDouble(0), a.getDouble(1), a.getDouble(2))

    /** Flat IntArray of (ix,iy,iz) triples; entries that are not numbers are skipped whole-triple-safe. */
    private fun triples(a: JSONArray?): IntArray {
        if (a == null) return IntArray(0)
        val out = ArrayList<Int>(a.length() * 3)
        for (i in 0 until a.length()) {
            val t = a.optJSONArray(i) ?: continue
            if (t.length() < 3) continue
            out.add(t.optInt(0)); out.add(t.optInt(1)); out.add(t.optInt(2))
        }
        return out.toIntArray()
    }

    private fun polyline(a: JSONArray?): List<DoubleArray>? {
        if (a == null || a.length() == 0) return null
        val out = ArrayList<DoubleArray>(a.length())
        for (i in 0 until a.length()) xyzOrNull(a.optJSONArray(i))?.let { out.add(it) }
        return if (out.isEmpty()) null else out
    }
}
