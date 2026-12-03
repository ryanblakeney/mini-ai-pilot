package com.ryan.dronerelay

import java.io.File

/**
 * Crash recovery for flight recordings (pure JVM — no Android types, JVM-testable like the other
 * plain-logic files). upload() only runs from Recorder.stop(), so a SIGKILL or a pulled battery
 * mid-record leaves a partial flight_*.jsonl stranded on the phone forever. The sweep finds every
 * never-uploaded flight_*.jsonl in the flights dir, hands it to the uploader and renames successes
 * to <name>.uploaded so they are never re-posted. Files are never deleted; a failed upload is left
 * in place for a later sweep.
 */
object FlightRecovery {
    /**
     * @param skip   a file to leave alone (e.g. the one currently being recorded).
     * @param uploader returns true on a successful upload; false leaves the file for a later sweep.
     * @return the names uploaded during this sweep.
     */
    fun sweep(dir: File, skip: (File) -> Boolean = { false }, uploader: (File) -> Boolean): List<String> {
        val files = dir.listFiles()?.sortedBy { it.name } ?: return emptyList()
        val uploaded = mutableListOf<String>()
        for (f in files) {
            if (!f.isFile) continue
            if (!f.name.startsWith("flight_") || !f.name.endsWith(".jsonl")) continue   // *.jsonl.uploaded can never match
            if (skip(f)) continue
            if (uploader(f)) {
                f.renameTo(File(f.parentFile, f.name + ".uploaded"))   // best-effort: worst case a re-post next boot
                uploaded += f.name
            }
        }
        return uploaded
    }
}
