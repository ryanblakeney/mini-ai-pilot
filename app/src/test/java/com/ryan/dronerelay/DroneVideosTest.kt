package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

/**
 * VID-1c: the pure logic behind the "Drone videos" screen.
 *  - DroneVideos.matchClips: clip -> flight via the k:'e' cam-rec-file events VID-1a wrote into the flight logs
 *    (exact eventJson shape produced by Recorder; junk lines and unreadable logs are survived, never trusted).
 *  - UploadQueue videos: flights/videos/<flight>/<clip> joins the ONE persistent queue AFTER logs and frames,
 *    per-dir ".uploaded" manifest confirm (restart-safe), Wi-Fi-only network gate, and ".part" staging stays invisible.
 */
class DroneVideosTest {
    @get:Rule val tmp = TemporaryFolder()

    private fun camRecFileLine(name: String, t: Long = 1L) =
        """{"k":"e","t":$t,"e":"cam-rec-file","i":"$name (3 file(s) on SD, index 7, refresh: ok)"}"""

    @Test fun clipInLineNamesOnlyCamRecFileEvents() {
        assertEquals("DJI_0025.MP4", DroneVideos.clipInLine(camRecFileLine("DJI_0025.MP4")))
        assertNull(DroneVideos.clipInLine("""{"k":"e","t":1,"e":"cam-rec-stop","i":"stopRecordVideo ok"}"""))
        assertNull(DroneVideos.clipInLine("""{"k":"t","t":1}"""))
        assertNull(DroneVideos.clipInLine(""))
    }

    @Test fun matchClips_mapsEachClipToTheLogThatRecordedIt() {
        val fl = tmp.newFolder("flights")
        File(fl, "flight_A.jsonl").writeText("""{"k":"ov","t":1}""" + "\n" + camRecFileLine("DJI_0001.MP4") + "\n")
        File(fl, "flight_B.jsonl").writeText(camRecFileLine("DJI_0002.MOV") + "\n" + camRecFileLine("DJI_0003.MP4") + "\n")
        File(fl, "flight_C.jsonl").writeText("""{"k":"e","e":"cam-rec-fail","i":"start: SD card not exist"}""" + "\n")   // failed flight: no file event
        File(fl, "notes.txt").writeText(camRecFileLine("DJI_9999.MP4"))   // not a jsonl -> ignored
        val m = DroneVideos.matchClips(fl)
        assertEquals(mapOf("DJI_0001.MP4" to "flight_A", "DJI_0002.MOV" to "flight_B", "DJI_0003.MP4" to "flight_B"), m)
    }

    @Test fun matchClips_survivesJunkAndKeepsTheFirstMatch() {
        val fl = tmp.newFolder("flights")
        File(fl, "flight_A.jsonl").writeText(camRecFileLine("DJI_0001.MP4") + "\n")
        File(fl, "flight_B.jsonl").writeText("}{ not json at all\n" + camRecFileLine("DJI_0001.MP4") + "\n")   // same clip recorded twice
        val m = DroneVideos.matchClips(fl)
        assertEquals("flight_A", m["DJI_0001.MP4"])   // earliest log wins
    }

    @Test fun videoDirAndSizeMb() {
        val fl = tmp.newFolder("flights2")
        assertEquals(File(fl, "videos/flight_A"), DroneVideos.videoDir(fl, "flight_A"))
        assertEquals(File(fl, "videos/unmatched"), DroneVideos.videoDir(fl, null))
        assertEquals(File(fl, "videos/unmatched"), DroneVideos.videoDir(fl, ""))
        assertEquals("18.5 MB", DroneVideos.sizeMb((18.5 * 1048576).toLong()))
        assertEquals("0.0 MB", DroneVideos.sizeMb(0))
        assertTrue(DroneVideos.MANUAL_HOWTO.contains("USB-C") && DroneVideos.MANUAL_HOWTO.contains("microSD"))
    }

    // ---------------- the persistent queue takes videos ----------------

    private fun videoQueue(fl: File, sink: MutableList<String>, videoNet: () -> Boolean = { true }) = UploadQueue(fl,
        uploadLog = { f -> sink += "log:${f.name}"; true },
        uploadFrame = { f, b -> sink += "$b/${f.name}"; true },
        framesNetworkOk = { true },
        uploadVideo = { f, b -> sink += "video:$b/${f.name}"; true },
        videosNetworkOk = videoNet,
        onLog = {}, sleep = {})

    @Test fun videosQueueLast_confirmManifest_restartSafe() {
        val fl = tmp.newFolder("flights")
        File(fl, "flight_A.jsonl").writeText("""{"k":"t"}""" + "\n")
        val fr = File(fl, "frames/flight_A").also { it.mkdirs() }; File(fr, "frame_1.jpg").writeBytes(byteArrayOf(1))
        val vd = DroneVideos.videoDir(fl, "flight_A").also { it.mkdirs() }
        File(vd, "DJI_0001.MP4").writeBytes(ByteArray(10) { 7 })
        File(vd, "DJI_0002.part").writeBytes(ByteArray(5))                 // half download: invisible to the queue
        File(vd, ".part-DJI_0003").mkdirs().also { File(vd, ".part-DJI_0003/x").writeText("x") }  // staging dir: invisible
        File(fl, "videos/empty_flight").mkdirs()   // empty dir: nothing
        val sink = mutableListOf<String>()
        val q = videoQueue(fl, sink)
        val r = q.runOnce()
        assertEquals(UploadQueue.Stop.DONE, r.stop)
        assertEquals(listOf("log:flight_A.jsonl", "flight_A/frame_1.jpg", "video:flight_A/DJI_0001.MP4"), sink)  // videos LAST
        assertEquals(setOf("DJI_0001.MP4"), q.confirmedFrames(vd))          // per-dir manifest
        assertFalse(q.deletable(File(vd, "DJI_0002.part")))                 // never deletable: never even queued
        assertTrue(q.deletable(File(vd, "DJI_0001.MP4")))
        sink.clear()
        assertEquals(UploadQueue.Stop.NOTHING, videoQueue(fl, sink).runOnce().stop)   // restart: nothing re-sent
    }

    @Test fun videosRespectTheWifiOnlyPolicy_logsAndFramesStillGo() {
        val fl = tmp.newFolder("flights")
        File(fl, "flight_A.jsonl").writeText("""{"k":"t"}""" + "\n")
        val vd = DroneVideos.videoDir(fl, "flight_A").also { it.mkdirs() }
        File(vd, "DJI_0001.MP4").writeBytes(ByteArray(10))
        val sink = mutableListOf<String>()
        val r = videoQueue(fl, sink, videoNet = { false }).runOnce()       // no Wi-Fi
        assertEquals(UploadQueue.Stop.NO_NETWORK, r.stop)
        assertEquals(listOf("log:flight_A.jsonl"), sink)                   // small stuff goes anyway (logsNetworkOk default true)
        assertTrue(q0Pending(vd))                                          // the video is still queued
        val sink2 = mutableListOf<String>()
        assertEquals(UploadQueue.Stop.DONE, videoQueue(fl, sink2, videoNet = { true }).runOnce().stop)
        assertEquals(listOf("video:flight_A/DJI_0001.MP4"), sink2)         // and it resumes where it stopped
    }

    private fun q0Pending(vd: File) = File(vd, "DJI_0001.MP4").exists() && !File(vd, UploadQueue.MANIFEST).exists()
}
