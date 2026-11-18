package com.ryan.dronerelay

import java.io.File
import java.util.Locale

/** One video file on the drone's microSD (VID-1c "Drone videos" screen). flight = the app flight it was recorded with, null = unmatched. */
data class OnboardClip(val name: String, val sizeBytes: Long, val createdMs: Long, val flight: String?)

/**
 * VID-1c: pure logic behind the "Drone videos" screen.
 *
 * Flight matching: VID-1a already writes a k:'e' "cam-rec-file" event into the flight log the moment
 * MediaManager can list the clip (CameraRecorder.scheduleFileList), so a clip belongs to the flight whose
 * log names it. [matchClips] scans the local flight logs for those events — no extra state, and it works
 * for logs written days ago. A clip named by several logs keeps the FIRST (logs sorted by name = by start time).
 *
 * Downloads land in flights/videos/<flight-or-unmatched>/<clip>; the persistent [UploadQueue] picks them up
 * from there (Wi-Fi only by default — the files are large). Partial downloads use a ".part" name so a
 * half-downloaded clip can never enter the upload queue. Pure JVM, unit-tested.
 */
object DroneVideos {
    /** Honest manual path (the card's words): works even when the Mini's media download is unsupported. */
    const val MANUAL_HOWTO = "Manual way (always works): power off the drone, take the microSD card out, " +
        "put it in a USB-C card reader on the phone, and copy the video out with the Files app."

    private val camRecFileRx = Regex(""""e":"cam-rec-file","i":"([^"]+)"""")

    /** The clip name a cam-rec-file event line names (i = "<name> (<detail>)"), null for any other line. */
    fun clipInLine(line: String): String? =
        camRecFileRx.find(line)?.groupValues?.get(1)?.substringBefore(" (")?.trim()?.takeIf { it.isNotEmpty() }

    /** clip file name -> flight log base name ("flight_20261118_153000"), from every local jsonl. */
    fun matchClips(flightsDir: File): Map<String, String> {
        val out = LinkedHashMap<String, String>()
        flightsDir.listFiles()?.filter { it.isFile && it.name.endsWith(".jsonl") }?.sortedBy { it.name }?.forEach { f ->
            runCatching { f.useLines { seq -> seq.forEach { l -> clipInLine(l)?.let { out.putIfAbsent(it, f.nameWithoutExtension) } } } }
        }
        return out
    }

    /** Where a clip downloaded to [flight] lives (and where the queue finds it). */
    fun videoDir(flightsDir: File, flight: String?): File =
        File(flightsDir, "videos/" + (flight?.takeIf { it.isNotBlank() } ?: "unmatched"))

    /** "18.4 MB" for the screen (files are large: MB, not KB). */
    fun sizeMb(bytes: Long): String = String.format(Locale.US, "%.1f MB", bytes / 1048576.0)
}
