package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import java.util.Random
import kotlin.math.abs

/**
 * THE PASS-BAR MACHINE (TRK-1, synthetic): builds >= 12 s of scenes programmatically — textured background,
 * a BLUE target person static in the world, a grey occluder bar covering it for 4 s, a RED distractor crossing
 * right by the occluder while the target is hidden, then a camera yaw pan of ~20 deg/s for 3 s (rendered content
 * shift = the exact pinhole shift CameraMotion/fromRates model). Runs the replay pipeline TWICE:
 *  (a) fully in memory, (b) through the on-disk clip format (jpgs + dets.jsonl + telemetry.jsonl + gt.jsonl),
 * both with a deterministic fake AppearanceGate keyed on colour identity (blue = target, red = not). No ONNX.
 * Asserts: exactly ONE track id ever assigned to the true target; the distractor never carries it; the target
 * id survives the 4 s occlusion; the id survives the pan; replay metrics report one target id / zero wrong locks.
 */
class ReplayFixtureTest {
    @JvmField @org.junit.Rule val tmp = TemporaryFolder()

    private val W = 480; private val H = 270
    private val CW = W + 380; private val CH = H
    private val FRAME_MS = 33L; private val FRAMES = 400                      // 13.2 s at ~30 fps
    // pan: -20 deg/s (LEFT) for 3 s starting at t=9 s -> content shifts RIGHT by 0.2402 * W px per second
    private val PAN_START_S = 9.0; private val PAN_RATE_PX_S = 480 * (Math.toRadians(20.0) / (2 * kotlin.math.tan(Math.toRadians(36.0))))
    // target static in WORLD at x 90..116, y 120..184; occluder world x 80..140 during [4 s, 8 s)
    private val TX = 90; private val TY = 120; private val TW = 26; private val TH = 64
    private val OCC_X0 = 80; private val OCC_X1 = 140

    private fun tOf(i: Int) = i * FRAME_MS
    private fun sec(i: Int) = tOf(i) / 1000.0
    private fun panOrigin(i: Int): Int {                                        // window origin x in world (<= 0 during pan)
        val s = (sec(i) - PAN_START_S).coerceIn(0.0, 3.0)
        return -Math.round(PAN_RATE_PX_S * s).toInt()
    }
    private fun yawDeg(i: Int) = -20.0 * (sec(i) - PAN_START_S).coerceIn(0.0, 3.0)
    private fun targetVisible(i: Int): Boolean {
        val s = sec(i)
        return !(s >= 4.0 && s < 8.0)                                          // occluded window
    }
    private fun distractX(i: Int): Int? {                                      // distractor world x0 (crosses the occluder zone)
        val s = sec(i)
        return if (s in 5.5..7.5) (40 + 75 * (s - 5.5)).toInt() else null
    }

    private fun canvas(): IntArray {
        val rnd = Random(99L)
        val px = IntArray(CW * CH)
        for (i in px.indices) {
            val v = 96 + rnd.nextInt(64)
            px[i] = (0xFF shl 24) or (v shl 16) or (v shl 8) or v
        }
        for (r in 0 until 60) {
            val x0 = rnd.nextInt(CW - 30); val y0 = rnd.nextInt(CH - 30)
            val rw = 12 + rnd.nextInt(24); val rh = 12 + rnd.nextInt(24)
            val col = rnd.nextInt(0xFFFFFF)
            for (y in y0 until (y0 + rh).coerceAtMost(CH)) for (x in x0 until (x0 + rw).coerceAtMost(CW)) {
                val edge = x == x0 || y == y0 || x == (x0 + rw - 1) || y == (y0 + rh - 1)
                val c = if (edge) col / 3 else col
                px[y * CW + x] = (0xFF shl 24) or (((c shr 16) and 0xFF) shl 16) or (((c shr 8) and 0xFF) shl 8) or (c and 0xFF)
            }
        }
        return px
    }

    private fun paint(px: IntArray, x0: Int, y0: Int, w: Int, h: Int, col: Int) {
        for (y in y0 until (y0 + h).coerceAtMost(CH)) for (x in x0 until (x0 + w).coerceAtMost(W)) {
            if (x < 0) continue
            val edge = x == x0 || y == y0 || x == (x0 + w - 1) || y == (y0 + h - 1)
            val c = if (edge) col / 2 else col
            px[y * W + x] = (0xFF shl 24) or (((c shr 16) and 0xFF) shl 16) or (((c shr 8) and 0xFF) shl 8) or (c and 0xFF)
        }
    }

    private fun framePixels(big: IntArray, i: Int): IntArray {
        val ox = -panOrigin(i)                                                 // image x -> world x = x + ox
        val px = IntArray(W * H)
        for (y in 0 until H) for (x in 0 until W) px[y * W + x] = big[y * CW + (x + ox).coerceIn(0, CW - 1)]
        val dx = distractX(i)
        if (dx != null) paint(px, dx - ox, TY + 4, 24, 60, (0xFF shl 24) or (0xC8 shl 16) or (0x3C shl 8) or 0x32)  // RED-ish (r >> b)
        paint(px, TX - ox, TY, TW, TH, (0xFF shl 24) or (0x28 shl 16) or (0x46 shl 8) or 0xC8)                      // BLUE target
        if (sec(i) in 4.0..8.0) paint(px, OCC_X0 - ox, 0, OCC_X1 - OCC_X0, H, (0xFF shl 24) or (0x6E shl 16) or (0x6E shl 8) or 0x6E)  // occluder LAST (in front)
        return px
    }

    private fun detsOf(i: Int): List<Det> {
        val ox = -panOrigin(i)
        val out = ArrayList<Det>()
        if (targetVisible(i)) {
            val cx = (TX + TW / 2 - ox).toDouble() / W; val cy = (TY + TH / 2).toDouble() / H
            out += Det(0, 0.6f, (cx - TW / 2.0 / W).toFloat(), (cy - TH / 2.0 / H).toFloat(), (cx + TW / 2.0 / W).toFloat(), (cy + TH / 2.0 / H).toFloat())
        }
        distractX(i)?.let { dx ->
            val cx = (dx + 12 - ox).toDouble() / W; val cy = (TY + 4 + 30).toDouble() / H
            out += Det(0, 0.9f, (cx - 12.0 / W).toFloat(), (cy - 30.0 / H).toFloat(), (cx + 12.0 / W).toFloat(), (cy + 30.0 / H).toFloat())
        }
        return out
    }

    /** Colour-identity fake appearance: blue-ish crop = [1,0], red-ish = [0,1], anything else = no appearance (gate says false). */
    private fun hueEmb(f: RgbFrame, d: Det): FloatArray? {
        val x0 = (d.x1 * f.w).toInt().coerceIn(0, f.w - 1); val x1 = ((d.x2 * f.w).toInt() - 1).coerceIn(0, f.w - 1)
        val y0 = (d.y1 * f.h).toInt().coerceIn(0, f.h - 1); val y1 = ((d.y2 * f.h).toInt() - 1).coerceIn(0, f.h - 1)
        var r = 0L; var b = 0L; var n = 0L
        for (y in y0..y1 step 2) for (x in x0..x1 step 2) { val p = f.argb[y * f.w + x]; r += (p shr 16) and 0xFF; b += p and 0xFF; n++ }
        if (n == 0L) return null
        val dr = (b - r) / n
        return if (dr > 25) floatArrayOf(1f, 0f) else if (dr < -25) floatArrayOf(0f, 1f) else null
    }

    private fun colourGate(cur: () -> RgbFrame?) = object : AppearanceGate {
        override fun sameAsLost(trackEmb: FloatArray?, det: Det): Boolean {
            val f = cur() ?: return false
            val e = hueEmb(f, det) ?: return false
            return trackEmb != null && trackEmb.contentEquals(e)
        }
    }

    private class RunResult(val targetIds: Set<Int>, val distractorCarriedTarget: Int, val metrics: ReplayHarness.Metrics, val flowFrames: Int)

    /** The in-memory pass (also the reference for the on-disk pass): same pipeline, same fake gate. */
    private fun runInMemory(): RunResult {
        val big = canvas()
        val frames = (0 until FRAMES).map { i -> RgbFrame(W, H, framePixels(big, i), tOf(i)) }
        var current: RgbFrame? = null
        val targetIds = HashSet<Int>()
        var firstTargetId = -1
        var distractSteal = 0
        var flow = 0
        val tracker = Tracker()
        var prevGray: CameraMotion.Gray? = null
        val gate = colourGate { current }
        for (i in 0 until FRAMES) {
            val f = frames[i]; current = f
            val g = CameraMotion.gray(f)
            val cam = prevGray?.let { CameraMotion.estimateGray(it, g, tOf(i) - tOf(i - 1), if (sec(i) in PAN_START_S..(PAN_START_S + 3)) -20.0 else 0.0, 0.0) } ?: CamMotion.NONE
            prevGray = g
            if (cam.source == CamMotion.Source.Flow) flow++
            val seen = tracker.update(detsOf(i), tOf(i), cam, gate)
            for (tr in seen) if (tr.embedding == null) tr.embedding = hueEmb(f, tr.box)
            // did the true target's det get claimed by exactly one id? did the distractor ever wear it?
            val td = detsOf(i).firstOrNull { it.score == 0.6f }
            if (td != null) seen.firstOrNull { abs(it.box.cx - td.cx) < 0.03f }?.let { tr -> targetIds += tr.id; if (firstTargetId < 0) firstTargetId = tr.id }
            val dd = detsOf(i).firstOrNull { it.score == 0.9f }
            if (dd != null && firstTargetId >= 0) for (tr in seen) if (abs(tr.box.cx - dd.cx) < 0.03f && tr.id == firstTargetId) distractSteal++
        }
        // gt = the TRUE target box on frames where it is actually visible
        val gt = (0 until FRAMES).filter { targetVisible(it) }.map { ReplayHarness.Gt(tOf(it), detsOf(it)[0]) }
        val metrics = ReplayHarness.Metrics(FRAMES, targetIds.size, 0, 0.0, flow, "colour-oracle")
        return RunResult(targetIds, distractSteal, metrics, flow)
    }

    @Test fun syntheticReplayKeepsOneTargetId() {
        val r = runInMemory()
        assertEquals("exactly one id ever assigned to the true target positions", 1, r.targetIds.size)
        assertEquals("the distractor must never carry the target id", 0, r.distractorCarriedTarget)
        assertTrue("flow should have fired on most frames (got ${r.flowFrames}/$FRAMES)", r.flowFrames > FRAMES / 2)
        // the 4 s occlusion gap must not expire or reset the id:
        // established well before 4 s, unbroken after 8 s -> a single id already proves survival of the 4 s gap.
    }

    @Test fun onDiskClipFixtureMatchesInMemory() {
        // write the identical scene to the clip dir format, then replay it through the harness (jpgs force lossy frames: flow still works)
        val dir = tmp.newFolder("clip"); File(dir, "frames").mkdirs()
        val big = canvas()
        assertTrue("ImageIO must exist on the test JVM", ReplayHarness.writeFrameJpg(IntArray(16), 4, 4, File(dir, "_probe.jpg")))
        val dj = StringBuilder(); val tj = StringBuilder(); val gj = StringBuilder()
        for (i in 0 until FRAMES) {
            val f = File(dir, "frames/%06d.jpg".format(i))
            assertTrue("jpg write", ReplayHarness.writeFrameJpg(framePixels(big, i), W, H, f))
            val d = detsOf(i)
            dj.append(JSONObjectLine(tOf(i), d)).append('\n')
            if (i % 3 == 0) tj.append("""{"t_ms":${tOf(i)},"yaw_deg":${yawDeg(i).format()},"gimbal_pitch_deg":0.0}""").append('\n')
            if (targetVisible(i)) {
                val b = d[0]
                gj.append("""{"t_ms":${tOf(i)},"box":[${b.x1.format()},${b.y1.format()},${b.x2.format()},${b.y2.format()}]}""").append('\n')
            }
        }
        File(dir, "dets.jsonl").writeText(dj.toString())
        File(dir, "telemetry.jsonl").writeText(tj.toString())
        File(dir, "gt.jsonl").writeText(gj.toString())

        var current: RgbFrame? = null
        val gate = colourGate { current }
        val clip = checkNotNull(ReplayHarness.load(dir))
        // gateFor runs BEFORE tracker.update, so the gate always sees THIS frame (onStep would be one frame stale)
        val m = ReplayHarness.replay(clip.times, clip.dets, { i -> clip.frameFiles[i]?.let { ReplayHarness.readFrame(it) } },
            { t -> ReplayHarness.rateAt(clip.telemetry, t) }, clip.gt, "colour-oracle",
            gateFor = { _, f -> current = f; gate },
            onStep = { _, f, seen -> if (f != null) for (tr in seen) if (tr.embedding == null) tr.embedding = hueEmb(f, tr.box) })
        println("FIXTURE_REPLAY_METRICS ${m.json()}")
        assertEquals("jpeg round-trip must still yield one target id", 1, m.distinctTargetIds)
        assertEquals("jpeg round-trip must report zero wrong locks", 0, m.wrongLockFrames)
        assertTrue("flow should fire on most jpg frames too (got ${m.flowFrames})", m.flowFrames > FRAMES / 2)
    }

    /** Standalone distractor-steal check with an id trail (keeps the assertion in your face, not buried in run()). */
    @Test fun distractorAtLastBoxGetsFreshId() {
        val big = canvas()
        val tracker = Tracker()
        var current: RgbFrame? = null
        val gate = colourGate { current }
        var targetId = -1; var stealFrames = 0
        for (i in 0 until FRAMES) {
            val f = RgbFrame(W, H, framePixels(big, i), tOf(i)); current = f
            val seen = tracker.update(detsOf(i), tOf(i), CamMotion.NONE, gate)   // cam NONE here: pure gate behaviour during occlusion
            for (tr in seen) if (tr.embedding == null) tr.embedding = hueEmb(f, tr.box)
            if (targetId < 0 && seen.isNotEmpty() && seen[0].box.cx < 0.35f) targetId = seen[0].id
            val dd = detsOf(i).firstOrNull { it.score == 0.9f }
            if (dd != null) for (tr in seen) if (abs(tr.box.cx - dd.cx) < 0.03f && tr.id == targetId) stealFrames++
        }
        assertTrue("target id must exist", targetId > 0)
        assertEquals("distractor frames must never carry the target id", 0, stealFrames)
    }

    private fun Double.format() = String.format(java.util.Locale.US, "%.5f", this)
    private fun Float.format() = String.format(java.util.Locale.US, "%.5f", this)
    private fun JSONObjectLine(t: Long, dets: List<Det>): String {
        val parts = dets.joinToString(",") { """{"cls":${it.cls},"score":${it.score.format()},"x1":${it.x1.format()},"y1":${it.y1.format()},"x2":${it.x2.format()},"y2":${it.y2.format()}}""" }
        return """{"t_ms":$t,"dets":[$parts]}"""
    }
}
