package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Test
import java.io.File

/**
 * OFFLINE clip replay — runs ONLY when env TRK_CLIP_DIR points at a clip directory (frames/%06d.jpg +
 * dets.jsonl + telemetry.jsonl, optional gt.jsonl); like ReidEvalTest it logs a skip and returns otherwise.
 * Optional env TRK_REID_ONNX enables the real OSNet gate via the desktop ONNX runtime (test-only dependency).
 * With gt.jsonl present it asserts wrongLockFrames == 0 and prints the metrics JSON line; without it the test
 * is pure report mode (asserts nothing).
 */
class TrackerReplayTest {
    @Test fun replayClip() {
        val dirStr = System.getenv("TRK_CLIP_DIR")
        if (dirStr == null) { println("TRK_CLIP_DIR unset - TrackerReplayTest skipped"); return }
        val dir = File(dirStr)
        val clip = ReplayHarness.load(dir)
        checkNotNull(clip) { "TRK_CLIP_DIR=$dirStr has no dets.jsonl" }
        val hasGt = clip.gt.isNotEmpty()
        println("replaying ${clip.times.size} frames from $dirStr (gt=${if (hasGt) "yes" else "no"})")
        val gate: DesktopReidGate? = try {
            val p = System.getenv("TRK_REID_ONNX")
            if (p == null) null else DesktopReidGate(p)
        } catch (e: Throwable) { println("TRK_REID_ONNX gate unavailable (${e.message}) - running without gate"); null }
        // tracks get an appearance embedding from the frame they are born on (mirrors what PerceptionEngine does live)
        val metrics = ReplayHarness.replay(
            clip.times, clip.dets, { i -> clip.frameFiles[i]?.let { ReplayHarness.readFrame(it) } },
            { t -> ReplayHarness.rateAt(clip.telemetry, t) }, clip.gt, if (gate != null) "osnet" else "none",
            gateFor = { _, f -> gate?.also { it.frame = f } },
            onStep = { _, f, seen -> if (gate != null && f != null) for (tr in seen) if (tr.embedding == null && tr.cls == 0) tr.embedding = gate.embed(f, tr.box) })
        println("REPLAY_METRICS ${metrics.json()}")
        if (hasGt) assertEquals("no frame may be claimed by a track whose first sighting missed the target", 0, metrics.wrongLockFrames)
    }
}
