package com.ryan.dronerelay.pilot.map

import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.DataInputStream
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * Real-flight replay harness (2026-11-17, Claude Code). NOT part of the MAP-1 acceptance steps.
 * Feeds recorded REC-1 frames (pose from the frame line, depth from the metric model, slant range) into the REAL RollingGrid
 * and dumps occupied/free cells + per-update timing. Skipped unless MAP1_REAL_DIR points at a directory with:
 *   <run>/meta.txt   "W H fx fy cx cy N"
 *   <run>/poses.csv  "tMs,north,east,down,yawDeg,camPitchDeg" (N lines)
 *   <run>/depth.f32  N*H*W little-endian float32 SLANT range (m); non-finite = no return
 * Output: <dir>/out/<run>_<live|keep>_{snap_<sec>,final_occ,final_free}.csv and <run>_timing.txt
 */
class Map1RealFlightHarness {
    @Test fun replay() {
        val dir = System.getenv("MAP1_REAL_DIR"); assumeTrue("MAP1_REAL_DIR not set", dir != null)
        val out = File(dir, "out").also { it.mkdirs() }
        for (run in File(dir).listFiles()!!.filter { it.isDirectory && File(it, "meta.txt").exists() }.sortedBy { it.name }) {
            val m = File(run, "meta.txt").readText().trim().split(" ")
            val w = m[0].toInt(); val h = m[1].toInt(); val fx = m[2].toFloat(); val fy = m[3].toFloat(); val cx = m[4].toFloat(); val cy = m[5].toFloat(); val n = m[6].toInt()
            val poses = File(run, "poses.csv").readLines().filter { it.isNotBlank() }.map { l -> val p = l.split(","); GridPose(p[0].toLong(), p[1].toFloat(), p[2].toFloat(), p[3].toFloat(), p[4].toFloat(), p[5].toFloat()) }
            require(poses.size == n) { "poses ${poses.size} != $n" }
            val live = RollingGrid(GridConfig())
            val keep = RollingGrid(GridConfig(decayTauMs = 1_000_000_000_000L))
            val timing = StringBuilder()
            val buf = ByteArray(w * h * 4)
            var nextSnap = poses[0].tMs
            DataInputStream(File(run, "depth.f32").inputStream().buffered(1 shl 20)).use { ins ->
                for (i in 0 until n) {
                    ins.readFully(buf)
                    val fb = ByteBuffer.wrap(buf).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer(); val d = FloatArray(w * h); fb.get(d)
                    val df = DepthFrame(poses[i].tMs, w, h, fx, fy, cx, cy, d)
                    val t0 = System.nanoTime(); live.update(poses[i], df); val t1 = System.nanoTime(); keep.update(poses[i], df); val t2 = System.nanoTime()
                    timing.append("$i,${poses[i].tMs},${(t1 - t0) / 1e6},${(t2 - t1) / 1e6}\n")
                    if (poses[i].tMs >= nextSnap) {
                        nextSnap += 10_000L
                        dump(live, poses[i], File(out, "${run.name}_live_snap_${(poses[i].tMs - poses[0].tMs) / 1000}.csv"), CellState.OCCUPIED)
                    }
                }
            }
            val last = poses.last()
            for ((name, g) in listOf("live" to live, "keep" to keep)) {
                dump(g, last, File(out, "${run.name}_${name}_final_occ.csv"), CellState.OCCUPIED)
                dump(g, last, File(out, "${run.name}_${name}_final_free.csv"), CellState.FREE)
            }
            File(out, "${run.name}_timing.txt").writeText(timing.toString())
            println("MAP1-REAL ${run.name}: frames=$n occ(live)=${live.occupiedCount(last.tMs)} occ(keep)=${keep.occupiedCount(last.tMs)}")
        }
    }

    private fun dump(g: RollingGrid, pose: GridPose, f: File, want: CellState) {
        val c = g.cfg.cell; val now = pose.tMs
        val hn = g.cfg.ringX / 2; val he = g.cfg.ringY / 2; val hd = g.cfg.ringZ / 2
        val cn = Math.floor((pose.north / c).toDouble()).toInt(); val ce = Math.floor((pose.east / c).toDouble()).toInt(); val cd = Math.floor((pose.down / c).toDouble()).toInt()
        f.bufferedWriter().use { wtr ->
            for (a in -hn + 1 until hn) for (b in -he + 1 until he) for (e in -hd + 1 until hd) {
                val n = (cn + a + 0.5f) * c; val ee = (ce + b + 0.5f) * c; val d = (cd + e + 0.5f) * c
                if (g.query(n, ee, d, now) == want) wtr.write("$n,$ee,$d\n")
            }
        }
    }
}
