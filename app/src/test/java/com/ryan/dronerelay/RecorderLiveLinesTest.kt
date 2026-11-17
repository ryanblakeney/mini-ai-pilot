package com.ryan.dronerelay

import android.app.Application
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import java.io.File

/** INT-1: the live-map lines (k:'g' grid snapshot, 'st' stage ms, 'ps' scale, 'sp' shadow decision) and the ultrasonic fields ride in the REC-1 flight file. */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34], application = Application::class)
class RecorderLiveLinesTest {
    @Before fun clean() { File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights").deleteRecursively() }
    private fun rig(): Recorder = Recorder(RuntimeEnvironment.getApplication(), {}, uploadFile = { true }).also { it.syncUploads = true; it.networkOk = { false } }
    private fun jsonl(): File = File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights").listFiles { _, n -> n.endsWith(".jsonl") }!!.single()

    @Test fun liveLinesAreWrittenOnlyWhileRecording() {
        val r = rig()
        r.live("""{"k":"st","t":1,"scale":1,"grid":2,"plan":3,"total":6}""")                 // not recording: dropped
        r.start()
        r.live("""{"k":"st","t":2,"scale":1,"grid":2,"plan":3,"total":6}""")
        r.live("""{"k":"g","t":2,"cell":0.25,"n":2,"pos":[0,0,-3],"c":[1,2,3,4,5,6]}""")
        r.live("""{"k":"sp","t":2,"beh":"CRUISE","clear":12.0,"stop":3.45,"brake":false,"backup":true}""")
        r.stop()
        val ks = jsonl().readLines().filter { it.isNotBlank() }.map { JSONObject(it).optString("k") }
        assertEquals(listOf("st", "g", "sp"), ks.filter { it in setOf("st", "g", "sp") })
    }
    @Test fun telemetryLineCarriesUltrasonicHeightAndFlag() {
        val r = rig(); r.start()
        r.telemetry(Telemetry(1000L, "t", 1.0, 2.0, 3.0, 33.0, -97.0, 2.5, 0.0, 0.0, 0.0, 80, -5.0, true, 12, ultrasonicM = 2.4, ultrasonicUsed = true))
        r.telemetry(Telemetry(2000L, "t", 1.0, 2.0, 3.0, 33.0, -97.0, 2.5, 0.0, 0.0, 0.0, 80, -5.0, true, 12))
        r.stop()
        val t = jsonl().readLines().filter { it.contains("\"k\":\"t\"") }.map { JSONObject(it) }
        assertEquals(2.4, t[0].getDouble("us"), 1e-6); assertTrue(t[0].getBoolean("usu"))
        assertTrue(t[1].isNull("us")); assertFalse(t[1].getBoolean("usu"))                  // NaN is written as null, never as an invalid JSON number
        assertEquals(-5.0, t[0].getDouble("gimbal"), 1e-6); assertEquals(1.0, t[0].getDouble("pitch"), 1e-6)
    }
}
