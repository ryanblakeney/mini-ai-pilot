package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.PoseTrue
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.cos
import kotlin.math.sin

/**
 * WEAVE-2R D-2 (t_17c7e9ca): `Plan3dEval --capture <dir>` bundle writer, WEAVE-1/CAM-O layout
 * (weave1_capture.py contract, per seed under <dir>/plan3d_seed<S>/):
 *   frames/f_%05d.jpg            the SCENE jpeg served by the bridge 'C' capture verb
 *   depths/step_%05d_depth.npy   float32 metres (from the normal 'D' stream), sky/invalid -> +inf
 *   frames.tsv                   'idx<TAB>name<TAB>wall_ts'
 *   poses.tsv                    'step<TAB>wall_ts<TAB>x<TAB>y<TAB>z<TAB>qw qx qy qz' (x=n, y=e,
 *                                z = DOWN metres), -1 boundary row written at settle
 *   meta.json                    run record (incl. leg_end_frame) + obstacles [{kind "box#i",
 *                                cx,cy,cz NED-down, sx,sy,sz}] from the scenes json boxes
 * Opt-in ONLY: without --capture nothing here is called and no 'C' request is ever sent.
 */
object Plan3dCapture {
    /** Decoded bridge 'C' capture reply: {t_ms, jpeg_b64} + local receive wall-clock ms. */
    class Reply(val bridgeTMs: Long, val jpg: ByteArray, val recvMs: Long)

    /** Yaw-only fallback quaternion (same convention as the fpvlog writer frames): yaw about DOWN. */
    fun yawQuaternion(yawDeg: Float): DoubleArray {
        val r = Math.toRadians(yawDeg.toDouble())
        return doubleArrayOf(cos(r / 2.0), 0.0, 0.0, sin(r / 2.0))
    }

    /** One poses.tsv row: 'step<TAB>wall_ts<TAB>x<TAB>y<TAB>z<TAB>qw qx qy qz', z = DOWN metres. */
    fun poseTsvLine(step: Long, wallSec: Double, p: PoseTrue): String {
        val q = p.quat ?: yawQuaternion(p.yawDeg)
        return "%d\t%.6f\t%.4f\t%.4f\t%.4f\t%.6f %.6f %.6f %.6f\n".format(
            step, wallSec, p.north.toDouble(), p.east.toDouble(), p.down.toDouble(),
            q[0], q[1], q[2], q[3],
        )
    }

    /** One frames.tsv row: 'idx<TAB>name<TAB>wall_ts'. */
    fun frameTsvLine(idx: Int, wallSec: Double): String =
        "%d\tf_%05d.jpg\t%.6f\n".format(idx, idx, wallSec)

    /** numpy v1.0 npy header for a (h, w) little-endian float32 C-order array, 64-byte aligned
     *  exactly like numpy.save (magic + version + LE u16 header length + padded dict + '\n'). */
    fun npyFloat32Header(h: Int, w: Int): ByteArray {
        var dict = "{'descr': '<f4', 'fortran_order': False, 'shape': ($h, $w), }"
        // numpy pads the dict so 10 + len(dict+'\n') is a multiple of 64 (Kotlin % can go
        // negative when the dict alone exceeds 64, so take the modulus FIRST).
        val pad = (64 - (10 + dict.length + 1) % 64) % 64
        dict += " ".repeat(pad) + "\n"
        val out = ByteArray(10 + dict.length)
        byteArrayOf(0x93.toByte(), 'N'.code.toByte(), 'U'.code.toByte(), 'M'.code.toByte(),
            'P'.code.toByte(), 'Y'.code.toByte(), 1, 0).copyInto(out, 0)
        out[8] = (dict.length and 0xFF).toByte()
        out[9] = ((dict.length ushr 8) and 0xFF).toByte()
        dict.toByteArray().copyInto(out, 10)
        return out
    }

    /** float32 little-endian row-major (h, w) depth bytes; sky/invalid (NaN, <= 0, non-finite)
     *  map to +inf exactly like WEAVE-1's `sky/invalid -> +inf` rule. */
    fun npyFloat32Bytes(depth: DepthFrame): ByteArray {
        val n = depth.width * depth.height
        val buf = ByteBuffer.allocate(n * 4).order(ByteOrder.LITTLE_ENDIAN)
        for (i in 0 until n) {
            val v = depth.meters[i]
            buf.putFloat(if (v.isFinite() && v > 0f) v else Float.POSITIVE_INFINITY)
        }
        return buf.array()
    }

    /** Write one bundle tick (jpg + npy + the two tsv appends). Frame and pose wall stamps are
     *  the runner's LOCAL receive time of the 'C' reply (PILOT-CORE clock rule). */
    fun writeFrame(dir: File, idx: Int, cap: Reply, depth: DepthFrame, pose: PoseTrue) {
        val wall = cap.recvMs / 1000.0
        File(dir, "frames/f_%05d.jpg".format(idx)).writeBytes(cap.jpg)
        File(dir, "depths/step_%05d_depth.npy".format(idx))
            .writeBytes(npyFloat32Header(depth.height, depth.width) + npyFloat32Bytes(depth))
        File(dir, "frames.tsv").appendText(frameTsvLine(idx, wall))
        File(dir, "poses.tsv").appendText(poseTsvLine(idx.toLong(), wall, pose))
    }

    /** meta.json: per-seed run record (leg_end_frame = last captured frame when the verdict is
     *  arrived, else -1) + obstacles [{kind "box#i", cx,cy,cz NED-down, sx,sy,sz}] (D-2: index
     *  labels — the band driver classifies flanks by geometry). */
    fun writeMeta(dir: File, seed: Int, igWeight: Float, frames: Int, legEndFrame: Int,
                  verdict: String, boxes: List<Box>) {
        val obstacles = JSONArray()
        boxes.forEachIndexed { i, b ->
            obstacles.put(
                JSONObject()
                    .put("kind", "box#$i")
                    .put("cx", b.north.toDouble()).put("cy", b.east.toDouble()).put("cz", b.down.toDouble())
                    .put("sx", b.sx.toDouble()).put("sy", b.sy.toDouble()).put("sz", b.sz.toDouble()),
            )
        }
        val meta = JSONObject()
            .put("schema", "weave2r-plan3d-v1")
            .put("run", JSONObject()
                .put("seed", seed)
                .put("ig_weight", igWeight.toDouble())
                .put("frames", frames)
                .put("leg_end_frame", legEndFrame)
                .put("verdict", verdict))
            .put("obstacles", obstacles)
        File(dir, "meta.json").writeText(meta.toString(1) + "\n")
    }
}
