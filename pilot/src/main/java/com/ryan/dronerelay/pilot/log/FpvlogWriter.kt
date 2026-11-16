package com.ryan.dronerelay.pilot.log

import org.json.JSONObject
import java.io.BufferedWriter
import java.io.FileWriter

/**
 * Writes the FROZEN fpvlog/1 format (VIZ-1, SPEC_fpvlog.md): UTF-8, one JSON object per line.
 * Line 0 is exactly one header; frame lines carry `seq`/`t` (t = seconds since header `t0`,
 * strictly ascending — the writer bumps a tie by 1 ms rather than violate the rule) and a
 * `pose` of `p` (3 numbers) + `q` (4 numbers, [w,x,y,z] AirSim order). org.json only, plain
 * buffered writer, flush every line (5 Hz — cheap, and a crash still leaves a valid log).
 *
 * `cam` is OPTIONAL here on purpose: the headless runner has no intrinsics and must not
 * invent them (note: viz/validate_fpvlog.py is stricter than the spec and demands cam —
 * that is a documented quirk of the validator, not a license to fabricate intrinsics).
 */
class FpvlogWriter(
    path: String,
    name: String,
    t0EpochSec: Double,
    cell: Float = 0.25f,
    cam: JSONObject? = null,
) {
    private val out = BufferedWriter(FileWriter(path))
    private var seq = 0
    private var lastT = Double.NEGATIVE_INFINITY

    init {
        val h = JSONObject()
            .put("rec", "hdr").put("v", 1).put("name", name)
            .put("t0", round(t0EpochSec, 3))
            .put("world", "NED").put("cell", cell.toDouble())
        if (cam != null) h.put("cam", cam)
        write(h)
    }

    /**
     * One frame line. p = world position [north,east,down] metres NED; q = [w,x,y,z];
     * tgt (optional) current goal triple; tag (optional) short honest free text.
     */
    fun frame(t: Double, p: DoubleArray, q: DoubleArray, tgt: DoubleArray? = null, tag: String? = null) {
        require(p.size == 3) { "pose.p needs 3 numbers" }
        require(q.size == 4) { "pose.q needs 4 numbers [w,x,y,z]" }
        var ts = t
        if (ts <= lastT) ts = lastT + 0.001          // strict ascension is a format rule, not a suggestion
        lastT = ts
        val f = JSONObject()
            .put("rec", "f").put("seq", seq++)
            .put("t", round(ts, 3))
            .put("pose", JSONObject()
                .put("p", arr(p, 4))
                .put("q", arr(q, 4)))
        if (tgt != null) { require(tgt.size == 3); f.put("tgt", arr(tgt, 4)) }
        if (tag != null) f.put("tag", tag)
        write(f)
    }

    fun close() { try { out.close() } catch (_: Exception) { } }

    private fun write(o: JSONObject) {
        out.write(o.toString())
        out.write("\n")
        out.flush()
    }

    private fun round(x: Double, dp: Int): Double {
        var m = 1.0; repeat(dp) { m *= 10.0 }
        return Math.round(x * m) / m
    }

    private fun arr(a: DoubleArray, dp: Int) = org.json.JSONArray().apply { for (v in a) put(round(v, dp)) }
}
