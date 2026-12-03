package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.io.File
import java.security.MessageDigest

/**
 * FlightRecovery.sweep: the crash-recovery path Recorder.recoverUnuploaded wires upload() into.
 * Recorder itself needs an Android Context so it is not JVM-testable here — the sweep logic is pure.
 * (Recorder.num, the NaN->null sanitizer, is private inside the Context-bound Recorder class,
 * so it cannot be unit-tested on plain JVM either; it is covered by the corpus validator instead.)
 */
class RecorderRecoveryTest {
    private fun sha256(f: File): String =
        MessageDigest.getInstance("SHA-256").digest(f.readBytes()).joinToString("") { "%02x".format(it) }

    private fun tempDir(): File =
        File(System.getProperty("java.io.tmpdir"), "rec-sweep-${System.nanoTime()}").also { it.mkdirs() }

    // a kill mid-record: valid lines then a last line truncated mid-write (the corpus defect shape)
    private val partial = """{"k":"t","t":1000,"pitch":0.5,"roll":null,"lat":null,"lon":null}
{"k":"t","t":1100,"pitch":0.6,"roll":null,"lat":null,"lon":null}
{"k":"t","t":1200,"pit"""

    private fun write(dir: File, name: String): File = File(dir, name).also { it.writeText(partial) }

    @Test fun truncatedPartialIsUploadedAndRenamedBytesUntouched() {
        val d = tempDir(); val f = write(d, "flight_20990101_000000.jsonl")
        val shaBefore = sha256(f)
        val seen = mutableListOf<String>()
        val uploaded = FlightRecovery.sweep(d) { seen += it.name; true }
        assertEquals(listOf("flight_20990101_000000.jsonl"), uploaded)
        assertEquals(listOf("flight_20990101_000000.jsonl"), seen)     // exactly one POST, whole bytes
        assertFalse(f.exists())
        val landed = File(d, "flight_20990101_000000.jsonl.uploaded")
        assertTrue(".uploaded rename missing", landed.exists())
        assertEquals("sweep must not alter a byte of the partial file", shaBefore, sha256(landed))
    }

    @Test fun failedUploaderLeavesTheFileForALaterSweep() {
        val d = tempDir(); val f = write(d, "flight_20990101_000001.jsonl")
        assertEquals(emptyList<String>(), FlightRecovery.sweep(d) { false })
        assertTrue("upload failed: file must stay put", f.exists())
        assertFalse(File(d, "flight_20990101_000001.jsonl.uploaded").exists())
        val retry = FlightRecovery.sweep(d) { true }                  // link comes back: same file uploads
        assertEquals(listOf("flight_20990101_000001.jsonl"), retry)
    }

    @Test fun alreadyUploadedFilesAreNeverReposted() {
        val d = tempDir()
        val done = write(d, "flight_20990101_000002.jsonl")
        val done2 = File(d, "flight_20990101_000002.jsonl.uploaded"); done.delete(); done2.writeText(partial)
        val seen = mutableListOf<String>()
        assertEquals(emptyList<String>(), FlightRecovery.sweep(d) { seen += it.name; true })
        assertEquals(emptyList<String>(), seen)
        assertTrue(done2.exists())                                    // never deleted, never renamed twice
    }

    @Test fun currentRecordingPassedViaSkipIsUntouched() {
        val d = tempDir()
        val current = write(d, "flight_20990101_000099.jsonl")       // the app is recording into this right now
        write(d, "flight_20990101_000003.jsonl")                     // left by the previous crash
        val uploaded = FlightRecovery.sweep(d, skip = { it == current }) { true }
        assertEquals(listOf("flight_20990101_000003.jsonl"), uploaded)
        assertTrue("the live recording must stay in place", current.exists())
        assertFalse(File(d, "flight_20990101_000099.jsonl.uploaded").exists())
        assertTrue(File(d, "flight_20990101_000003.jsonl.uploaded").exists())
    }

    @Test fun nonFlightFilesAreIgnored() {
        val d = tempDir()
        File(d, "app.log").writeText("not a flight")
        File(d, "flightly_notes.txt").writeText("nope")
        val seen = mutableListOf<String>()
        assertEquals(emptyList<String>(), FlightRecovery.sweep(d) { seen += it.name; true })
        assertEquals(emptyList<String>(), seen)
    }
}
