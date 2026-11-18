package com.ryan.dronerelay

import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

/**
 * REC-1 FrameRecorder core (pure JVM): k:'f' line contract, 5 Hz gate, cap, naming, summary median/max,
 * upload order + stop-after-3-consecutive-failures. Deterministic: injected clock, sync pipeline, fake
 * encoder (no Bitmaps), TemporaryFolder only, no sleeps. Median convention: sorted, lower-middle.
 */
class FrameRecorderTest {
    @JvmField @Rule val tmp = TemporaryFolder()!!
    private var clock = 0L
    private var teleNow: Telemetry? = null
    private val lines = mutableListOf<String>()
    private val logs = mutableListOf<String>()
    private val fakeJpg = byteArrayOf(0xff.toByte(), 0xd8.toByte(), 1, 2, 3)

    private fun tele(tMs: Long, lat: Double = 47.123, lon: Double = 9.234) = Telemetry(
        tMs, "test", 5.0, 6.0, 7.0, lat, lon, 30.5, 1.5, -2.5, 0.5, 80, -10.0, true, 12)

    private fun newRec(cap: Int = 3600, uploader: (File, String) -> Boolean = { _, _ -> true }): FrameRecorder {
        val dir = tmp.newFolder("flights", "frames", "flight_b")
        val r = FrameRecorder(onLog = { logs += it }, tele = { teleNow }, encoder = { fakeJpg },
            uploader = uploader, clock = { clock }, gateMs = 200, cap = cap, queueCap = 8, sync = true)
        r.begin(dir, "flight_b") { lines += it }
        return r
    }
    private fun framesDir() = tmp.root.walkTopDown().first { it.isDirectory && it.name == "flight_b" }

    /** capture-path pattern used by MainActivity: gate first, then offer with the arrival stamp. */
    private fun capture(r: FrameRecorder, frameMs: Long): Boolean =
        if (r.gate()) r.offer("payload", frameMs) else false

    @Before fun reset() { clock = 0; teleNow = null; lines.clear(); logs.clear() }

    // (a) exact k:'f' line for a known Telemetry + frameMs, incl. age math, img path, alt==altM, gimbal==gimbalPitch
    @Test fun frameLineExactContract() {
        teleNow = tele(1000)
        val r = newRec()
        clock = 1200
        assertTrue(capture(r, 1200))
        assertEquals(1, lines.size)
        val o = JSONObject(lines[0])
        assertEquals(setOf("k", "t", "img", "age", "lat", "lon", "alt", "vn", "ve", "vd", "pitch", "roll", "yaw", "gimbal", "us", "usok", "vp", "vts"),
            o.keys().asSequence().toSet())
        assertEquals("f", o.getString("k"))
        assertEquals(1200L, o.getLong("t"))
        assertEquals("frames/flight_b/frame_1200.jpg", o.getString("img"))
        assertEquals(200L, o.getLong("age"))                       // frameMs - t.tMs = 1200 - 1000
        assertEquals(47.123, o.getDouble("lat"), 1e-9)
        assertEquals(9.234, o.getDouble("lon"), 1e-9)
        assertEquals(30.5, o.getDouble("alt"), 1e-9)               // alt == altM
        assertEquals(1.5, o.getDouble("vn"), 1e-9)
        assertEquals(-2.5, o.getDouble("ve"), 1e-9)
        assertEquals(0.5, o.getDouble("vd"), 1e-9)
        assertEquals(5.0, o.getDouble("pitch"), 1e-9)
        assertEquals(6.0, o.getDouble("roll"), 1e-9)
        assertEquals(7.0, o.getDouble("yaw"), 1e-9)
        assertEquals(-10.0, o.getDouble("gimbal"), 1e-9)             // gimbal == gimbalPitch
        // v2 additive fields with a plain Telemetry: no ultrasonic reading, flags false, vts always null (MSDK 4.18 exposes no frame timestamp)
        assertTrue(o.isNull("us")); assertFalse(o.getBoolean("usok")); assertFalse(o.getBoolean("vp")); assertTrue(o.isNull("vts"))
        assertArrayEquals(fakeJpg, File(framesDir(), "frame_1200.jpg").readBytes())
    }

    // v2 additive fields carry the ultrasonic / vision-positioning facts when present (0.15.0-scale)
    @Test fun frameLineV2FieldsCarryUltrasonicAndVision() {
        teleNow = Telemetry(1000, "test", 5.0, 6.0, 7.0, 47.0, 9.0, 30.0, 1.0, 0.0, 0.0, 80, -10.0, true, 12,
            visionPos = true, ultrasonicM = 2.5, ultrasonicUsed = true)
        val r = newRec()
        clock = 1200
        assertTrue(capture(r, 1200))
        val o = JSONObject(lines[0])
        assertEquals(2.5, o.getDouble("us"), 1e-9)
        assertTrue(o.getBoolean("usok"))
        assertTrue(o.getBoolean("vp"))
        assertTrue(o.isNull("vts"))                                   // MSDK 4.18 has no decoder frame timestamp: honest null
    }

    @Test fun frameLineV2NullUltrasonicWhenNotInUse() {
        teleNow = Telemetry(1000, "test", 5.0, 6.0, 7.0, 47.0, 9.0, 30.0, 1.0, 0.0, 0.0, 80, -10.0, true, 12,
            visionPos = false, ultrasonicM = 3.0, ultrasonicUsed = false)  // a stale reading while not in use
        val r = newRec()
        clock = 1200
        assertTrue(capture(r, 1200))
        val o = JSONObject(lines[0])
        assertEquals(3.0, o.getDouble("us"), 1e-9)                   // the raw field rides through; usok says whether to believe it
        assertFalse(o.getBoolean("usok"))
        assertFalse(o.getBoolean("vp"))
    }

    // 0.15.0-scale SCALE mode: 10 Hz gate (100 ms) — REC-1's 200 ms gate stays byte-identical above
    @Test fun scaleModeGateIs100ms() {
        teleNow = tele(0)
        val dir = tmp.newFolder("flights", "frames", "flight_s")
        val r = FrameRecorder(onLog = { logs += it }, tele = { teleNow }, encoder = { fakeJpg }, scaleEncoder = { byteArrayOf(9, 9) },
            uploader = { _, _ -> true }, clock = { clock }, gateMs = 200, sync = true)
        r.begin(dir, "flight_s", scale = true) { lines += it }
        clock = 0; assertTrue(capture(r, 0))
        clock = 50; assertFalse(capture(r, 50))
        clock = 99; assertFalse(capture(r, 99))                      // 1 ms shy: blocked
        clock = 100; assertTrue(capture(r, 100))                     // exactly 100 ms: 10 Hz
        clock = 150; assertFalse(capture(r, 150))
        clock = 200; assertTrue(capture(r, 200))
        assertEquals(listOf(0L, 100L, 200L), lines.map { JSONObject(it).getLong("t") })
        r.finish()
    }

    // 0.15.0-scale SCALE mode: the SCALE encoder is chosen at begin(scale = true); REC-1 keeps the plain encoder
    @Test fun scaleModeSelectsScaleEncoder() {
        teleNow = tele(0)
        val dir = tmp.newFolder("flights", "frames", "flight_e")
        val scaleBytes = byteArrayOf(9, 8, 7)
        val r = FrameRecorder(onLog = { logs += it }, tele = { teleNow }, encoder = { fakeJpg }, scaleEncoder = { scaleBytes },
            uploader = { _, _ -> true }, clock = { clock }, sync = true)
        r.begin(dir, "flight_e", scale = true) { lines += it }
        clock = 0; assertTrue(capture(r, 0))
        assertArrayEquals(scaleBytes, File(dir, "frame_0.jpg").readBytes())
        r.finish()
        // a second begin WITHOUT scale switches back (gate + encoder reset per recording)
        val r2 = FrameRecorder(onLog = { logs += it }, tele = { teleNow }, encoder = { fakeJpg }, scaleEncoder = { scaleBytes },
            uploader = { _, _ -> true }, clock = { clock }, sync = true)
        r2.begin(dir, "flight_e") { lines += it }
        clock = 1000; assertTrue(r2.gate()); assertTrue(r2.offer("payload", 1000))
        assertArrayEquals(fakeJpg, File(dir, "frame_1000.jpg").readBytes())
        r2.finish()
    }

    @Test fun frameLineWithoutTelemetryAgeMinusOne() {
        teleNow = null
        val r = newRec()
        clock = 500
        assertTrue(capture(r, 500))
        val o = JSONObject(lines[0])
        assertEquals(-1L, o.getLong("age"))
        assertTrue(o.isNull("lat") && o.isNull("alt") && o.isNull("gimbal"))
    }

    // (b) 5 Hz gate on an injected clock; no double save inside 200 ms
    @Test fun gateFiveHertzNoDoubleSaveInside200ms() {
        teleNow = tele(0)
        val r = newRec()
        clock = 0; assertTrue(capture(r, 0))
        clock = 50; assertFalse(capture(r, 50))                    // 50 ms: blocked
        clock = 199; assertFalse(capture(r, 199))                  // 1 ms shy: blocked
        clock = 200; assertTrue(capture(r, 200))                   // exactly 200 ms: 5 Hz
        clock = 300; assertFalse(capture(r, 300))
        clock = 400; assertTrue(capture(r, 400))
        assertEquals(listOf(0L, 200L, 400L), lines.map { JSONObject(it).getLong("t") })
    }

    // (c) cap: drops counted, summary shows the cap form
    @Test fun capDropsAfterLimitSummaryShowsCap() {
        teleNow = tele(0)
        val r = newRec(cap = 3)
        for (i in 0 until 6) { clock = i * 200L; assertEquals(i < 3, capture(r, i * 200L)) }
        assertEquals(3, lines.size)                                 // only 3 saved
        val s = r.finish()!!
        assertTrue(s, s.startsWith("saved 3 dropped 3 (cap 3)"))
    }

    // (d) filename pattern + uniqueness + frames dir layout under <flightBase>
    @Test fun filenamePatternUniqueUnderFlightBaseDir() {
        teleNow = tele(0)
        val r = newRec()
        for (i in 0 until 4) { clock = i * 200L; assertTrue(capture(r, i * 200L)) }
        val names = framesDir().listFiles()!!.map { it.name }.sorted()
        assertEquals(listOf("frame_0.jpg", "frame_200.jpg", "frame_400.jpg", "frame_600.jpg"), names)
        assertEquals(names.distinct().size, names.size)
        assertEquals("frames", framesDir().parentFile.name)         // .../flights/frames/<flightBase>/
        r.finish()
    }

    // (e) summary: median (sort, lower-middle) + max over saved ages; -1 ages counted but excluded
    @Test fun summaryAgeMedianLowerMiddleAndMax() {
        val r = newRec()
        val ages = listOf(500L, 100L, -1L, 300L, 200L)              // crafted spread incl. one no-tele frame
        for ((i, age) in ages.withIndex()) {
            val frameMs = i * 200L
            clock = frameMs
            teleNow = if (age < 0) null else tele(frameMs - age)
            assertTrue(capture(r, frameMs))
        }
        val s = r.finish()!!
        assertTrue(s, s.startsWith("saved 5 dropped 0 cap 3600"))
        assertTrue(s, s.contains("age med 200"))                    // sorted [100,200,300,500] -> lower-middle = 200
        assertTrue(s, s.contains("age max 500"))
        assertTrue(s, s.contains("jpg ms avg"))
    }

    @Test fun summaryAgeMedNoneWhenNoTelemetryEver() {
        teleNow = null
        val r = newRec()
        clock = 0; assertTrue(capture(r, 0))
        clock = 200; assertTrue(capture(r, 200))
        val s = r.finish()!!
        assertTrue(s, s.contains("age med none"))
        assertTrue(s, s.contains("age max none"))
    }

    // (f) frames upload ascending by time, stop after 3 consecutive failures (consecutive: a success resets)
    @Test fun uploadOrderAscendingAndStopsAfterThreeConsecutiveFailures() {
        teleNow = tele(0)
        val tried = mutableListOf<String>()
        val r = newRec(uploader = { f, _ -> tried += f.name; false })
        for (i in 0 until 5) { clock = i * 200L; assertTrue(capture(r, i * 200L)) }
        r.finish()
        val (ok, total) = r.uploadAll()
        assertEquals(5, total)
        assertEquals(0, ok)
        assertEquals(listOf("frame_0.jpg", "frame_200.jpg", "frame_400.jpg"), tried)   // ascending, stopped at 3 fails
    }

    @Test fun uploadConsecutiveFailuresResetOnSuccess() {
        teleNow = tele(0)
        // pattern per attempt: ok, fail, fail, fail -> third CONSECUTIVE fail stops before frame_800's turn
        val pattern = listOf(true, false, false, false, true)
        val r = newRec()
        for (i in 0 until 5) { clock = i * 200L; assertTrue(capture(r, i * 200L)) }
        r.finish()
        var idx = 0
        val seq = mutableListOf<String>()
        val (ok, total) = r.uploadAll { f, _ -> seq += f.name; pattern[idx++] }
        assertEquals(4, seq.size)
        assertEquals(1, ok)
        assertEquals(5, total)
        assertEquals(listOf("frame_0.jpg", "frame_200.jpg", "frame_400.jpg", "frame_600.jpg"), seq)
    }
}
