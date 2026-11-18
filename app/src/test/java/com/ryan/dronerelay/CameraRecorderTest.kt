package com.ryan.dronerelay

import com.ryan.dronerelay.Preflight.Level
import org.junit.Assert.*
import org.junit.Test

/**
 * VID-1a: the drone-camera sync state machine (pure JVM, fake ops + injected clock, per the design note:
 * the real DJI camera cannot be tested here, so everything DJI lives behind [DroneCameraOps]).
 * Covers: settings gating, start/stop pairing, one-shot failure handling (no retry spam), the k:'cr'
 * cadence line format, the cam-rec-file follow-up after stop, and the quiet simulator skip.
 */
class CameraRecorderTest {

    /** Synchronous fake: every op completes immediately unless deferred. */
    private class FakeOps : DroneCameraOps {
        var present = true
        var prepareOk = true; var startOk = true; var stopOk = true
        var prepareDetail = "RECORD_VIDEO + VIDEO_NORMAL ok"
        var startDetail = "startRecordVideo ok"
        var stopDetail = "stopRecordVideo ok"
        var watchWorks = true
        var holdStart = false
        val calls = mutableListOf<String>()
        var secondsCb: ((Int) -> Unit)? = null
        var unwatchCount = 0
        val fileResults = ArrayDeque<Pair<String?, String>>()      // each newestVideoFile pops one
        var heldStart: ((Boolean, String) -> Unit)? = null

        override fun available(): Boolean { calls += "available"; return present }
        override fun prepareForVideo(done: (Boolean, String) -> Unit) {
            calls += "prepare"; done(prepareOk, if (prepareOk) prepareDetail else "prepare failed code=205 'camera not supported'")
        }
        override fun startRecord(done: (Boolean, String) -> Unit) {
            calls += "start"
            if (holdStart) { heldStart = done; return }
            done(startOk, if (startOk) startDetail else "start failed code=3102 'SD card not exist'")
        }
        override fun stopRecord(done: (Boolean, String) -> Unit) {
            calls += "stop"; done(stopOk, if (stopOk) stopDetail else "stop failed code=3111 'SD card full'")
        }
        override fun watchRecordingSeconds(onSeconds: (Int) -> Unit): (() -> Unit)? {
            calls += "watch"
            if (!watchWorks) return null
            secondsCb = onSeconds
            return { unwatchCount++ }
        }
        override fun newestVideoFile(done: (String?, String) -> Unit) {
            calls += "list"
            val r = if (fileResults.isEmpty()) null to "SD listing empty (file may not be flushed yet)" else fileResults.removeFirst()
            done(r.first, r.second)
        }
        // VID-1c seams (honest minimal fakes — the screen's logic is tested in DroneVideosTest, the DJI glue is not JVM-testable)
        var dlSupported = false
        override fun downloadSupported(): Boolean = dlSupported
        override fun listVideos(done: (List<OnboardClip>, String) -> Unit) { calls += "list-videos"; done(emptyList(), "fake ops: no listing") }
        override fun downloadVideo(name: String, destDir: java.io.File, onProgress: (Int) -> Unit, done: (Boolean, String) -> Unit) { calls += "download"; done(false, "fake ops: no download") }
    }

    private var now = 0L
    private val events = mutableListOf<Pair<String, String>>()
    private val late = mutableListOf<Pair<String, String>>()
    private val lines = mutableListOf<String>()
    private val logs = mutableListOf<String>()
    private val problems = mutableListOf<String>()
    private val scheduled = ArrayDeque<() -> Unit>()
    private var fake: FakeOps = FakeOps()
    private fun rig(enabled: Boolean = true): CameraRecorder {
        fake = FakeOps()
        return CameraRecorder(fake, log = { logs += it }, event = { k, i -> events += k to i }, lateEvent = { k, i -> late += k to i },
            line = { lines += it }, onProblem = { problems += it }, clock = { now },
            schedule = { _, action -> scheduled += action }).also { it.enabled = enabled }
    }
    /** Run every delayed action the recorder queued (the app's Handler would; tests drain on demand). */
    private fun drainScheduled() {
        var guard = 0
        while (scheduled.isNotEmpty() && guard++ < 10) scheduled.removeFirst().invoke()
    }

    @Test fun settingOffMeansZeroCameraCalls() {
        val c = rig(enabled = false)
        c.start(); now = 1500; c.tick(now)
        assertTrue(fake.calls.isEmpty())            // no available(), no prepare, no start — nothing
        assertTrue(events.isEmpty() && lines.isEmpty() && late.isEmpty())
        c.stop()
        assertTrue(fake.calls.isEmpty())
    }

    @Test fun startStopPairingAndCrCadence() {
        val c = rig(); now = 10_000
        c.start()
        assertEquals(listOf("available", "prepare", "start", "watch"), fake.calls)
        assertEquals(listOf("cam-rec-start" to "startRecordVideo ok"), events)     // k:'e' pairing + SDK result detail
        assertNotNull(fake.secondsCb)
        fake.secondsCb!!.invoke(2)                                                 // camera SystemState callback
        c.tick(10_500); assertTrue(lines.isEmpty())                                // not yet a full second
        c.tick(11_000)
        assertEquals(listOf("""{"k":"cr","t":11000,"cam":2}"""), lines)             // exact cadence line
        fake.secondsCb?.invoke(5)
        c.tick(11_900)
        c.tick(12_001)
        assertEquals(listOf("""{"k":"cr","t":11000,"cam":2}""", """{"k":"cr","t":12001,"cam":5}"""), lines)
        c.stop()
        assertEquals(listOf("stop"), fake.calls.drop(4))
        assertEquals(listOf("cam-rec-stop" to "stopRecordVideo ok"), late)          // paired stop event with SDK detail
        assertEquals(1, fake.unwatchCount)                                          // SystemState subscription dropped
        c.tick(13_001); assertEquals(2, lines.size)                                  // no cr lines after stop
    }

    @Test fun crReportsMinusOneUntilTheSystemStateCallbackArrives() {
        val c = rig(); now = 0
        c.start()
        c.tick(1_000)
        assertEquals(listOf("""{"k":"cr","t":1000,"cam":-1}"""), lines)              // honest: unknown, never faked
    }

    @Test fun watchUnavailableIsLoggedAndCrStillRuns() {
        val c = rig(); fake.watchWorks = false; now = 0
        c.start()
        assertTrue(logs.any { it.contains("no SystemState subscription") })
        c.tick(1_000)
        assertEquals(listOf("""{"k":"cr","t":1000,"cam":-1}"""), lines)
    }

    @Test fun startFailureIsOneLineNoRetryAndFramesUnaffected() {
        val c = rig(); fake.startOk = false
        c.start()
        assertEquals(1, logs.count { it.contains("FAILED") })
        assertTrue(logs.single { it.contains("FAILED") }.contains("code=3102"))       // honest SDK error code
        assertTrue(logs.single { it.contains("FAILED") }.contains("app frame recording continues"))
        assertEquals(listOf("cam-rec-fail" to "start: start failed code=3102 'SD card not exist'"), events)
        assertEquals(1, problems.size)
        assertEquals(1, fake.calls.count { it == "start" })                            // NO retry
        now = 9_000; c.tick(9_500); c.tick(10_000)
        assertTrue(lines.isEmpty())                                                    // no cr lines ever
        c.stop()
        assertEquals(0, fake.calls.count { it == "stop" })                             // nothing was recording: no stop sent
        c.start()                                                                      // the NEXT recording gets a fresh attempt
        assertEquals(2, fake.calls.count { it == "prepare" })
    }

    @Test fun prepareFailureNeverReachesStartRecord() {
        val c = rig(); fake.prepareOk = false
        c.start()
        assertEquals(listOf("available", "prepare"), fake.calls)
        assertEquals(listOf("cam-rec-fail" to "prepare video mode: prepare failed code=205 'camera not supported'"), events)
        assertEquals(1, logs.count { it.contains("FAILED") })
    }

    @Test fun stopFailureIsOneHonestLineWithProblem() {
        val c = rig(); fake.stopOk = false
        c.start(); c.stop()
        assertEquals(1, logs.count { it.contains("stop FAILED") })
        assertTrue(logs.single { it.contains("stop FAILED") }.contains("code=3111"))   // e.g. SD card full
        assertEquals(listOf("cam-rec-stop" to "FAILED: stop failed code=3111 'SD card full'"), late)
        assertEquals(1, problems.size)
    }

    @Test fun stopWhileStartStillInFlightIgnoresTheLateSuccess() {
        val c = rig(); fake.holdStart = true                                         // the start request never completes (Mavic Mini may do this)
        c.start()
        assertEquals(CameraRecorder.State.Starting, c.state)
        c.stop()
        assertEquals(CameraRecorder.State.Idle, c.state)
        fake.heldStart!!.invoke(true, "startRecordVideo ok")                          // the late start result: stale, must be ignored
        assertTrue(events.none { it.first == "cam-rec-start" })                        // stale: never pairs with anything
        assertTrue(late.isEmpty())
        now = 5_000; c.tick(5_500); assertTrue(lines.isEmpty())
    }

    @Test fun noAircraftSkipsQuietlyWithOneLinePerRecording() {
        val c = rig(); fake.present = false
        c.start(); now = 3_000; c.tick(3_000); c.tick(4_000)
        assertEquals(listOf("drone camera recording skipped: no aircraft"), logs)       // exactly one line
        assertEquals(listOf("available"), fake.calls)                                   // no camera calls at all
        assertTrue(events.isEmpty() && lines.isEmpty() && late.isEmpty())
        c.stop()
        assertEquals(listOf("available"), fake.calls)                                   // stop: nothing to stop
    }

    @Test fun camRecFileEventArrivesAfterStopOnlyOnce() {
        val c = rig()
        c.start(); c.stop()
        assertEquals(listOf("available", "prepare", "start", "watch", "stop"), fake.calls)
        fake.fileResults.add(null to "SD listing empty (file may not be flushed yet)")   // +5 s: not flushed yet
        fake.fileResults.add("DJI_0007.MOV" to "3 file(s) on SD, index 7, refresh: ok")  // +15 s: there it is
        drainScheduled()
        assertEquals(listOf("cam-rec-stop" to "stopRecordVideo ok", "cam-rec-file" to "DJI_0007.MOV (3 file(s) on SD, index 7, refresh: ok)"), late)
        assertEquals(2, fake.calls.count { it == "list" })                               // third attempt short-circuited
    }

    // ---------- Preflight CHECKS item (pure) ----------
    private fun good() = Preflight.PfInputs(linkUp = true, sats = 14, gpsLevel = 4, homeSet = true, batteryPct = 90, batteryTempC = 28f,
        compassError = false, compassCalibrating = false, calState = "", imuPreheating = false, gimbalPitch = -15.0, diags = emptyList(), diagsSeen = true)

    @Test fun cameraProblemAddsOneAmberChecksItemAndNeverBlocks() {
        assertTrue(Preflight.items(good()).none { it.key == "camrec" })                  // no problem: no item
        val items = Preflight.items(good().copy(camProblem = "start failed code=3102 'SD card not exist'"))
        val cam = items.single { it.key == "camrec" }
        assertEquals(Level.WARN, cam.level)
        assertTrue(cam.text.contains("3102"))
        assertTrue(Preflight.autopilotBlockers(items).isEmpty())                          // WARN: must never block the autopilot
        assertTrue(Preflight.buttonText(items).startsWith("CHECKS: 1"))                   // shows in the button count
    }

    @Test fun cameraProblemStillShowsWhenLinkIsDown() {
        val items = Preflight.items(good().copy(linkUp = false, camProblem = "stop failed: SD card full"))
        assertEquals(2, items.size)
        assertEquals(Level.WARN, items.first { it.key == "camrec" }.level)
    }
}
