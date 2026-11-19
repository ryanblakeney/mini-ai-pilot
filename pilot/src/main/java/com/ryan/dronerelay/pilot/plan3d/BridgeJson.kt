package com.ryan.dronerelay.pilot.plan3d

import com.ryan.dronerelay.pilot.map.DepthFrame
import org.json.JSONArray
import org.json.JSONObject

/**
 * Pure parsers for the SIM-1 v2 bridge payloads the PLAN-3D eval consumes. Timestamps are ALWAYS
 * the caller's LOCAL receive time (PILOT-CORE clock rule — the bridge clock is never used).
 */

/** A sampled pose from the P frame's `"true"` block (the perfect-eyes ground truth).
 *  `quat` = WEAVE-2R D-2 ADDITIVE ground-truth quaternion w,x,y,z from the bridge
 *  (get_ground_truth_kinematics); null when the bridge predates the field — every
 *  pre-WEAVE-2R fixture parses exactly as before (parsePoseTrue only ADDs this read). */
data class PoseTrue(val tMs: Long, val north: Float, val east: Float, val alt: Float,
                   val velN: Float, val velE: Float, val velD: Float, val yawDeg: Float,
                   val quat: DoubleArray? = null) {
    /** NED down (positive down) = -alt. */
    val down: Float get() = -alt
}

/** Parse a bridge `P` payload; uses ONLY the `"true"` sub-object. recvMs = local receive time. */
fun parsePoseTrue(js: String, recvMs: Long): PoseTrue {
    val t = JSONObject(js).getJSONObject("true")
    val quat = if (t.has("w") && t.has("x") && t.has("y") && t.has("z"))
        doubleArrayOf(t.getDouble("w"), t.getDouble("x"), t.getDouble("y"), t.getDouble("z"))
    else null
    return PoseTrue(
        recvMs,
        t.getDouble("n").toFloat(), t.getDouble("e").toFloat(), t.getDouble("alt").toFloat(),
        t.getDouble("vn").toFloat(), t.getDouble("ve").toFloat(), t.getDouble("vd").toFloat(),
        t.getDouble("yaw_deg").toFloat(),
        quat,
    )
}

/**
 * Parse a bridge `D` depth payload into the MAP-1 [DepthFrame] for the w x h grid.
 * Intrinsics arrive in FULL-frame pixels (fw x fh) and are SCALED to the grid:
 * fx*w/fw, fy*h/fh, cx*w/fw, cy*h/fh. Invalid cells (<= 0, all-invalid blocks emit -1.0) map to
 * Float.NaN — the MAP-1 "no return" contract. meters is row-major. Parsing is generic in w/h.
 * PLAN-3Db (t_2875e54f): the bridge ships the depth NATIVELY at 448x252 (fw=fw, h=fh, dmode
 * "native") and adds `cam_pitch_deg` (the -15 deg gimbal), parsed onto DepthFrame.camPitchDeg;
 * absent => 0f, so every pre-PLAN-3Db fixture still parses. The older FIX G contract
 * (192x108 5x5px block-MEDIAN, sx = w/fw = 192/960 = 0.2) stays supported by the same generic
 * scaling — see DepthParse192x108Test in :pilot-runner for the pinned legacy numbers.
 */
fun parseDepthJson(js: String, recvMs: Long): DepthFrame {
    val j = JSONObject(js)
    val w = j.getInt("w"); val h = j.getInt("h")
    val fw = if (j.has("fw")) j.getInt("fw") else 960
    val fh = if (j.has("fh")) j.getInt("fh") else 540
    val sx = w.toDouble() / fw; val sy = h.toDouble() / fh
    val camPitchDeg = if (j.has("cam_pitch_deg")) j.getDouble("cam_pitch_deg").toFloat() else 0f
    val d = j.getJSONArray("d")
    require(d.length() == w * h) { "D payload d has ${d.length()} entries, expected ${w * h}" }
    val meters = FloatArray(w * h)
    for (i in 0 until w * h) {
        val v = d.getDouble(i).toFloat()
        meters[i] = if (v <= 0f || !v.isFinite()) Float.NaN else v
    }
    return DepthFrame(
        recvMs, w, h,
        (j.getDouble("fx") * sx).toFloat(), (j.getDouble("fy") * sy).toFloat(),
        (j.getDouble("cx") * sx).toFloat(), (j.getDouble("cy") * sy).toFloat(),
        meters, camPitchDeg = camPitchDeg,
    )
}

/** Parse an obstacles array (bridge scene_load reply or plan3d_scenes.json) into [Box]es. */
fun boxesFromJsonArray(arr: JSONArray): List<Box> {
    val out = ArrayList<Box>(arr.length())
    for (i in 0 until arr.length()) {
        val o = arr.getJSONObject(i)
        out.add(Box(
            o.getDouble("cx").toFloat(), o.getDouble("cy").toFloat(), o.getDouble("cz").toFloat(),
            o.getDouble("sx").toFloat(), o.getDouble("sy").toFloat(), o.getDouble("sz").toFloat(),
        ))
    }
    return out
}
