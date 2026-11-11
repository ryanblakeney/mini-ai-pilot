package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Rect
import android.view.View
import android.view.ViewGroup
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
 * + the Step-C editor rows) by design, so assertions only concern the chrome. STOP must sit in
 * EXACTLY the FlyHud rule: 200x60 bottom-centre, 10dp bottom margin, and it never overlaps the
 * top bar OR any Step-C editor / hold-to-fly row (the editor strip is laid out ABOVE STOP).
 * Tiles are blank offline — the PNGs showing an empty map is expected.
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

    private fun build(): Pair<MapPage, Int> {
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {}))
        fakeState(mp)
        return Pair(mp, if (mp.mapView == null) 0 else 1)
    }

    private fun relayout(mp: MapPage, w: Int, h: Int) {
        mp.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        mp.layout(0, 0, w, h)
    }

    private fun assertOnScreen(v: View, w: Int, h: Int, name: String) {
        val r = rectOf(v)
        assertTrue("$name ${r.toShortString()} inside ${w}x$h", r.left >= 0 && r.top >= 0 && r.right <= w && r.bottom <= h)
        assertTrue("$name ${r.toShortString()} >=48dp", r.width() >= 48 && r.height() >= 48)
    }

    private fun shot(mp: MapPage, w: Int, h: Int, png: String) {
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots")
        dir.mkdirs()
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        bmp.eraseColor(Color.BLACK)
        mp.draw(Canvas(bmp))
        FileOutputStream(File(dir, png)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("screenshot written", File(dir, png).length() > 1000)
    }

    private fun assertLayout(w: Int, hgt: Int, png: String, editorPng: String?) {
        val (mp, haveMap) = build()
        relayout(mp, w, hgt)
        // all touch controls on-screen and >=48dp
        for (v in listOf(mp.videoBtn, mp.stopBtn)) assertOnScreen(v, w, hgt, "control")
        // status strip visible on-screen
        val s = rectOf(mp.statusTv)
        assertTrue("status strip inside", s.left >= 0 && s.top >= 0 && s.right <= w && s.bottom <= hgt)
        // STOP: the exact FlyHud rule — 200x60 bottom-centre with a 10dp bottom margin (density 1 => px)
        val stop = rectOf(mp.stopBtn)
        assertEquals(200, stop.width()); assertEquals(60, stop.height())
        assertEquals(w / 2 - 100, stop.left)
        assertEquals(hgt - 10, stop.bottom)
        // STOP never under the top bar: top bar is the parent's first child (video=0 if map present)
        val topBar = if (haveMap == 1) (mp.getChildAt(1) as ViewGroup) else (mp.getChildAt(0) as ViewGroup)
        assertFalse("STOP not overlapped by the top bar", Rect.intersects(stop, rectOf(topBar)))
        // info strip on-screen and shows live data
        val info = rectOf(mp.infoTv)
        assertTrue("info strip inside", info.left >= 0 && info.top >= 0 && info.right <= w && info.bottom <= hgt)
        assertEquals("72%", mp.batteryTv.text.toString())
        assertTrue(mp.infoTv.text.toString().startsWith("trail 25 pts"))
        // map_view present or gracefully absent (headless guard)
        if (haveMap == 1) assertTrue("mapView fills page", rectOf(mp.mapView!!).width() == w)

        // ---------- NAV1 C: editor row + Check button on-screen, >=48dp, and NEVER over STOP ----------
        for (v in listOf(mp.addWpBtn, mp.undoBtn, mp.clearBtn, mp.saveBtn, mp.openBtn, mp.checkBtn))
            assertOnScreen(v, w, hgt, "editor control")
        val edit = rectOf(mp.editBar)
        val check = rectOf(mp.checkBtn)
        assertTrue("edit bar sits above STOP", edit.bottom <= stop.top)
        assertTrue("check button does not touch STOP", !Rect.intersects(stop, check))
        assertTrue("check button does not touch the edit bar", !Rect.intersects(edit, check))
        // live length/time label is populated from the plan
        assertTrue("stats label live", mp.statsTv.text.toString().contains(" m ~ "))

        // ---------- NAV1 D: offline controls (top bar) — >=48dp, never colliding with STOP ----------
        for (v in listOf(mp.saveAreaBtn, mp.offlineBtn)) assertOnScreen(v, w, hgt, "offline control")
        assertFalse("save-area button does not touch STOP", Rect.intersects(stop, rectOf(mp.saveAreaBtn)))
        assertFalse("offline toggle does not touch STOP", Rect.intersects(stop, rectOf(mp.offlineBtn)))

        // ---------- per-waypoint editor strip (as opened by long-press) ----------
        mp.showWpEditor(1)
        relayout(mp, w, hgt)
        val strip = rectOf(mp.wpStrip)
        assertTrue("wp strip visible", mp.wpStrip.visibility == View.VISIBLE)
        assertTrue("wp strip inside", strip.left >= 0 && strip.top >= 0 && strip.right <= w && strip.bottom <= hgt)
        assertTrue("wp strip >=48dp tall", strip.height() >= 48)
        assertTrue("wp strip above STOP", strip.bottom <= stop.top)
        assertEquals(9, mp.wpStrip.childCount)   // label + 8 buttons (H± v± h± type del)
        for (i in 1 until mp.wpStrip.childCount)  // every BUTTON in the strip is a >=48dp target (index 0 is the label)
            assertOnScreen(mp.wpStrip.getChildAt(i), w, hgt, "wp strip control $i")
        assertTrue("strip labels the wp", mp.wpInfoTv.text.toString().startsWith("wp 2/3"))

        shot(mp, w, hgt, png)
        if (editorPng != null) shot(mp, w, hgt, editorPng)

        // ---------- hold-to-fly button exists and takes over the Check slot after the checklist ----------
        mp.enterHoldToFly()
        relayout(mp, w, hgt)
        assertEquals(View.GONE, mp.checkBtn.visibility)
        assertEquals(View.VISIBLE, mp.holdBtn.visibility)
        assertOnScreen(mp.holdBtn, w, hgt, "hold-to-fly")
        assertTrue("hold button above STOP", rectOf(mp.holdBtn).bottom <= stop.top)
        assertTrue("hold label", mp.holdTv.text.contains("HOLD"))

        // ---------- runtime controls exist (hidden until ROUTE) ----------
        assertEquals(View.GONE, mp.pauseBtn.visibility)
        assertEquals(View.GONE, mp.skipBtn.visibility)
        mp.setRunning(true)
        assertEquals(View.VISIBLE, mp.pauseBtn.visibility)
        assertEquals(View.VISIBLE, mp.skipBtn.visibility)
        assertFalse("edit frozen while running", mp.addWpBtn.isEnabled)
        assertEquals("route running", mp.checkBtn.text.toString())
        mp.setRunning(false)
        assertEquals(View.GONE, mp.pauseBtn.visibility)
    }

    @Test fun coverScreen() = assertLayout(954, 415, "map_cover.png", "map_editor.png")
    @Test fun innerScreen() = assertLayout(1020, 394, "map_inner.png", null)
}
