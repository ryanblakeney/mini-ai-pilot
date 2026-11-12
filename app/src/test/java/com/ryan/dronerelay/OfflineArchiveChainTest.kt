package com.ryan.dronerelay

import android.app.Application
import android.util.Base64
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.osmdroid.config.Configuration
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File
import java.nio.file.Files

/**
 * Proves the CRITICAL NAV1-D fix end-to-end (real SQLite + real PNG decode under Robolectric):
 * an MBTiles file written by OfflineTiles.androidExec is ACTUALLY served through the provider's
 * archive chain. The old private ArchivingProvider registered ZERO archives (osmdroid 6.1.18
 * runs createArchiveProvider during super-init, before any Kotlin subclass property is assigned)
 * — getProviderExists + probeArchiveTile are exactly what that bug could never pass. The provider
 * is built WITHOUT any MapView, so nothing here may rely on subclass properties during super-init.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class)
class OfflineArchiveChainTest {

    /** a real 1x1 PNG — NATIVE graphics mode decodes it into a real Drawable */
    private val png1x1: ByteArray by lazy {
        Base64.decode(
            "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8BQDwAEhQGAhKmMIQAAAABJRU5ErkJggg==",
            Base64.DEFAULT,
        )
    }

    @Test fun mbTilesArchiveIsWiredIntoTheChainAndServesItsTile() {
        val app = RuntimeEnvironment.getApplication()
        MapPage.initOsmdroid(app)
        val base = Files.createTempDirectory("osmo-archive-test").toFile()
        Configuration.getInstance().osmdroidBasePath = base   // nothing scans a stale path

        // a real 1-tile MBTiles on disk (androidExec applies the TMS row flip the 6.1.18
        // MBTilesFileArchive query actually asks for: tile_row = 2^z - y - 1)
        val mb = File(base, "offline.mbtiles")
        val exec = OfflineTiles.androidExec(mb)
        try {
            val written = OfflineTiles.write(exec, listOf(OfflineTiles.TileRef(15, 5, 7)), fetch = { png1x1 })
            assertEquals(1, written)
        } finally { exec.close() }
        assertEquals("countTilesOnDisk reads back the real SQLite file", 1, OfflineTiles.countTilesOnDisk(mb))

        val prov = newOfflineTileProvider(app, mb)
        assertTrue("our archive module IS the module on the provider chain",
            prov.getProviderExists(prov.archiveModule))
        assertNotNull("THE acceptance assertion: the archive chain serves the MBTiles tile",
            prov.probeArchiveTile(5, 7, 15))
        assertNull("a missing tile is not served", prov.probeArchiveTile(6, 7, 15))
    }
}
