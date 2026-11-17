package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

/** 0.13.19-field: the ONE persistent upload queue (logs + frames): manifests, add-during-upload, restart resume, confirm-before-delete. */
class UploadQueueTest {
    @get:Rule val tmp = TemporaryFolder()

    private fun flights(): File = tmp.newFolder("flights")
    private fun log(fl: File, name: String) = File(fl, "$name.jsonl").also { it.writeText("{\"k\":\"t\"}\n") }
    private fun frames(fl: File, base: String, vararg names: String): File =
        File(fl, "frames/$base").also { d -> d.mkdirs(); names.forEach { File(d, it).writeBytes(byteArrayOf(1, 2, 3)) } }

    private class Sink { val sent = mutableListOf<String>(); var ok: (String) -> Boolean = { true } }
    private fun q(fl: File, s: Sink, net: () -> Boolean = { true }, logs: MutableList<String> = mutableListOf(), clock: () -> Long = { 0L },
                  onSend: (String) -> Unit = {}) = UploadQueue(fl,
        uploadLog = { f -> val k = "log:${f.name}"; onSend(k); s.sent += k; s.ok(k) },
        uploadFrame = { f, b -> val k = "$b/${f.name}"; onSend(k); s.sent += k; s.ok(k) },
        framesNetworkOk = net, onLog = { logs += it }, sleep = {}, clock = clock)

    @Test fun logsFirstThenFramesOldestFirst_andManifests() {
        val fl = flights(); log(fl, "flight_B"); log(fl, "flight_A")
        val dA = frames(fl, "flight_A", "frame_2.jpg", "frame_1.jpg"); frames(fl, "flight_B", "frame_9.jpg")
        val s = Sink(); val queue = q(fl, s)
        assertEquals(UploadQueue.Result(5, 0, UploadQueue.Stop.DONE), queue.runOnce())
        assertEquals(listOf("log:flight_A.jsonl", "log:flight_B.jsonl", "flight_A/frame_1.jpg", "flight_A/frame_2.jpg", "flight_B/frame_9.jpg"), s.sent)
        assertEquals(setOf("flight_A.jsonl", "flight_B.jsonl"), queue.confirmedLogs())
        assertEquals(setOf("frame_1.jpg", "frame_2.jpg"), queue.confirmedFrames(dA))
        s.sent.clear(); assertEquals(UploadQueue.Stop.NOTHING, q(fl, s).runOnce().stop); assertTrue(s.sent.isEmpty())
    }

    @Test fun newRecordingAddedDuringUpload_isPickedUpInTheSameRun_neverCancels() {
        val fl = flights(); frames(fl, "flight_A", "frame_1.jpg", "frame_2.jpg"); val s = Sink(); var added = false
        val queue = q(fl, s, onSend = { k -> if (k == "flight_A/frame_1.jpg" && !added) { added = true; log(fl, "flight_C"); frames(fl, "flight_C", "frame_5.jpg") } })
        val r = queue.runOnce()
        assertEquals(UploadQueue.Stop.DONE, r.stop); assertEquals(4, r.uploaded)
        assertEquals(listOf("flight_A/frame_1.jpg", "flight_A/frame_2.jpg", "log:flight_C.jsonl", "flight_C/frame_5.jpg"), s.sent)
    }

    @Test fun activeRecordingIsSkippedUntilItFinishes() {
        val fl = flights(); log(fl, "flight_LIVE"); frames(fl, "flight_LIVE", "frame_1.jpg"); log(fl, "flight_OLD")
        val s = Sink(); var active = UploadQueue.Active("flight_LIVE.jsonl", "flight_LIVE")
        q(fl, s).runOnce { active }
        assertEquals(listOf("log:flight_OLD.jsonl"), s.sent)
        active = UploadQueue.Active.NONE; s.sent.clear(); q(fl, s).runOnce { active }
        assertEquals(listOf("log:flight_LIVE.jsonl", "flight_LIVE/frame_1.jpg"), s.sent)
    }

    @Test fun restartResume_afterProcessDeathMidRun() {
        val fl = flights(); frames(fl, "flight_A", "frame_1.jpg", "frame_2.jpg", "frame_3.jpg")
        val s = Sink(); var n = 0
        s.ok = { k -> if (k.endsWith("frame_2.jpg") && n++ < 10) false else true }   // server dies at frame 2
        val first = q(fl, s).runOnce()
        assertEquals(UploadQueue.Result(1, 2, UploadQueue.Stop.SERVER), first)
        // "process restart": a brand-new queue object reads only the disk
        s.sent.clear(); s.ok = { true }
        val second = q(fl, s).runOnce()
        assertEquals(UploadQueue.Result(2, 0, UploadQueue.Stop.DONE), second)
        assertEquals(listOf("flight_A/frame_2.jpg", "flight_A/frame_3.jpg"), s.sent)   // frame_1 not re-sent
    }

    @Test fun confirmBeforeDelete_onlyConfirmedFilesAreDeletable_andNothingIsDeleted() {
        val fl = flights(); val lg = log(fl, "flight_A"); val d = frames(fl, "flight_A", "frame_1.jpg", "frame_2.jpg")
        val s = Sink(); s.ok = { k -> !k.endsWith("frame_2.jpg") }
        val queue = q(fl, s); queue.runOnce()
        assertTrue(queue.deletable(lg)); assertTrue(queue.deletable(File(d, "frame_1.jpg")))
        assertFalse(queue.deletable(File(d, "frame_2.jpg")))                                   // server never confirmed it
        assertTrue(lg.exists()); assertEquals(2, d.listFiles()!!.count { it.name.endsWith(".jpg") })   // the queue itself deletes nothing
    }

    @Test fun framesWaitForAllowedNetwork_logsStillGo() {
        val fl = flights(); log(fl, "flight_A"); frames(fl, "flight_A", "frame_1.jpg")
        val s = Sink(); val logs = mutableListOf<String>()
        val r = q(fl, s, net = { false }, logs = logs).runOnce()
        assertEquals(UploadQueue.Result(1, 1, UploadQueue.Stop.NO_NETWORK), r)
        assertEquals(listOf("log:flight_A.jsonl"), s.sent)
        assertTrue(logs.any { it.contains("waiting for Wi-Fi") })
    }

    @Test fun retriesThenStopsOnServerFailure_throwsCountAsFailures() {
        val fl = flights(); val d = frames(fl, "flight_A", "frame_1.jpg")
        val queue = UploadQueue(fl, { true }, { _, _ -> throw java.io.IOException("refused") }, { true }, sleep = {})
        assertEquals(UploadQueue.Result(0, 1, UploadQueue.Stop.SERVER), queue.runOnce())
        assertTrue(queue.confirmedFrames(d).isEmpty())
        var tries = 0; val slept = mutableListOf<Long>()
        val q2 = UploadQueue(fl, { true }, { _, _ -> ++tries >= 3 }, { true }, sleep = { slept += it }, retryDelaysMs = listOf(1_000L, 4_000L))
        assertEquals(UploadQueue.Stop.DONE, q2.runOnce().stop); assertEquals(listOf(1_000L, 4_000L), slept)
    }

    @Test fun progressLogThrottledTo10s() {
        val fl = flights(); frames(fl, "flight_A", *(1..6).map { "frame_$it.jpg" }.toTypedArray())
        var t = 0L; val logs = mutableListOf<String>()
        q(fl, Sink(), logs = logs, clock = { t += 4_000L; t }).runOnce()                     // every file "takes" 4 s
        assertEquals("upload queue: 6 files left", logs.first())
        assertEquals("upload queue: 0 files left (6 uploaded)", logs.last())
        val mids = logs.drop(1).dropLast(1)
        assertTrue(mids.toString(), mids.size in 1..3)                                         // not one line per file
    }

    @Test fun passBackoff() {
        assertEquals(30_000L, UploadQueue.nextPassDelayMs(1)); assertEquals(60_000L, UploadQueue.nextPassDelayMs(2)); assertEquals(480_000L, UploadQueue.nextPassDelayMs(9))
    }

    @Test fun emptyOrMissingDirIsHarmless() {
        assertEquals(UploadQueue.Stop.NOTHING, q(File(tmp.root, "none"), Sink()).runOnce().stop)
    }
}
