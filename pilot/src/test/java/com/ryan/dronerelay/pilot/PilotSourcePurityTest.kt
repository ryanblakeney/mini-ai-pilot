package com.ryan.dronerelay.pilot

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/**
 * The :pilot module ships inside the phone app: it must never hard-code a sim bridge IP.
 * 192.168.68.98 = Linux sim VM 'simvm' default; 100.121.140.22 = the Yoga. Both may only
 * exist as defaults/env in the :pilot-runner CLI, never in :pilot sources.
 */
class PilotSourcePurityTest {
    private val forbiddenIps = listOf("192.168.68.98", "100.121.140.22")

    @Test fun pilotMainSourcesContainNoSimIps() {
        // Gradle test JVM CWD is the module dir (pilot/); tolerate repo-root CWD too.
        val main = listOf(File("src/main"), File("pilot/src/main")).firstOrNull { it.isDirectory }
        assertTrue("could not locate pilot/src/main from ${File("").absolutePath}", main != null)
        val offenders = main!!.walkTopDown()
            .filter { it.isFile && (it.extension == "kt" || it.extension == "kts") }
            .filter { f -> forbiddenIps.any { ip -> f.readText().contains(ip) } }
            .map { it.path }
            .toList()
        assertFalse("hard-coded sim IP in :pilot sources: $offenders", offenders.isNotEmpty())
    }
}
