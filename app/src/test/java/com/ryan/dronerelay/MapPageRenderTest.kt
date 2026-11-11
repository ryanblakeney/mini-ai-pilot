package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Rect
import android.view.View
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File
import java.io.FileOutputStream

/**
 * Lays out the NAV1 map page at the same two fold sizes as HudRenderTest (density 1). If the
 * osmdroid MapView cannot boot headless the page must still deliver its chrome (Video/STOP/status
 * by design), so assertions only concern the chrome. STOP must sit in EXACTLY the FlyHud rule:
 * 200x60 bottom-centre, 10dp bottom margin, and it never overlaps the top bar. Tiles are blank
 * offline — the PNGs showing an empty map is expected.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class MapPageRenderTest {

    private fun rectOf(v: View): Rect {
        var x = 0; var y = 0
        var cur: View? = v
        while (cur != null) {
            x += cur.left + cur.translationX.toInt()
            y += cur.top + cur.translationY.toInt()
            cur = cur.parent as? View
        }
        return Rect(x, y, x + v.width, y + v.height)
    }

    private fun fakeState(mp: MapPage) {
        mp.setStatus("Sim: connected   mode HOLD")
        val h0 = 30.5000; val o0 = -90.9500
        val plan = RoutePlan("Field test", listOf(
            Waypoint(h0 + 0.0004, o0 + 0.0004, 5f),
            Waypoint(h0 + 0.0009, o0 + 0.0006, 8f, hoverSec = 10),
            Waypoint(h0 + 0.0012, o0 - 0.0005, 5f, type = WaypointType.LANDING),
        ))
        mp.setPlan(plan)
        mp.setActiveLeg(1)
        mp.setGeofenceM(40f)
        // feed a trail of fixes (5 Hz style, identical consecutive points are skipped by the page)
        for (i in 0 until 25) {
            mp.onTelemetry(Telemetry(
                tMs = 1_000L + i * 200, source = "test", pitch = 0.0, roll = 0.0, yaw = (i * 9).toDouble(),
                lat = h0 + i * 0.00003, lon = o0 + i * 0.00002, altM = 5.0 + i * 0.1,
                velN = 0.8, velE = 0.4, velD = 0.0, batteryPct = 72, gimbalPitch = 0.0,
                flying = true, sats = 14, homeLat = h0, homeLon = o0, homeSet = true,
            ))
        }
    }

    private fun build(w: Int, h: Int): Pair<MapPage, Int> {
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {}))
        fakeState(mp)
        mp.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        mp.layout(0, 0, w, h)
        return Pair(mp, if (mp.mapView == null) 0 else 1)
    }

    private fun assertLayout(w: Int, hgt: Int, png: String) {
        val (mp, haveMap) = build(w, hgt)
        // all touch controls on-screen and >=48dp
        for (v in listOf(mp.videoBtn, mp.stopBtn)) {
            val r = rectOf(v)
            assertTrue("control ${r.toShortString()} inside ${w}x$hgt", r.left >= 0 && r.top >= 0 && r.right <= w && r.bottom <= hgt)
            assertTrue("control ${r.toShortString()} >=48dp (${r.width()}x${r.height()})", r.width() >= 48 && r.height() >= 48)
        }
        // status strip visible on-screen
        val s = rectOf(mp.statusTv)
        assertTrue("status strip inside", s.left >= 0 && s.top >= 0 && s.right <= w && s.bottom <= hgt)
        // STOP: the exact FlyHud rule — 200x60 bottom-centre with a 10dp bottom margin (density 1 => px)
        val stop = rectOf(mp.stopBtn)
        assertEquals(200, stop.width()); assertEquals(60, stop.height())
        assertEquals(w / 2 - 100, stop.left)
        assertEquals(hgt - 10, stop.bottom)
        // STOP never under the top bar: top bar is the parent's first child (video=0 if map present)
        val topBar = if (haveMap == 1) (mp.getChildAt(1) as android.view.ViewGroup) else (mp.getChildAt(0) as android.view.ViewGroup)
        assertFalse("STOP not overlapped by the top bar", Rect.intersects(stop, rectOf(topBar)))
        // info strip on-screen and shows live data
        val info = rectOf(mp.infoTv)
        assertTrue("info strip inside", info.left >= 0 && info.top >= 0 && info.right <= w && info.bottom <= hgt)
        assertEquals("72%", mp.batteryTv.text.toString())
        assertTrue(mp.infoTv.text.toString().startsWith("trail 25 pts"))
        // map_view present or gracefully absent (headless guard)
        if (haveMap == 1) assertTrue("mapView fills page", rectOf(mp.mapView!!).width() == w)

        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots")
        dir.mkdirs()
        val bmp = Bitmap.createBitmap(w, hgt, Bitmap.Config.ARGB_8888)
        bmp.eraseColor(Color.BLACK)
        mp.draw(Canvas(bmp))
        FileOutputStream(File(dir, png)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("screenshot written", File(dir, png).length() > 1000)
    }

    @Test fun coverScreen() = assertLayout(954, 415, "map_cover.png")
    @Test fun innerScreen() = assertLayout(1020, 394, "map_inner.png")
}
