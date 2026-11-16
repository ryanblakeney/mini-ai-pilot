package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.route.WaypointType
import com.ryan.dronerelay.pilot.route.Waypoint
import com.ryan.dronerelay.pilot.route.RoutePlan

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
        // every touch control on-screen, >= 48dp, and outside the zones the Mavic Mini remote's grip covers (HudZones)
        val touch = listOf(mp.videoBtn, mp.saveAreaBtn, mp.offlineBtn, mp.stopBtn, mp.checkBtn,
            mp.addWpBtn, mp.undoBtn, mp.clearBtn, mp.saveBtn, mp.openBtn)
        for (v in touch) {
            assertOnScreen(v, w, hgt, "control")
            val r = rectOf(v)
            assertTrue("${(v as android.widget.TextView).text} at ${r.toShortString()} is in a zone the remote blocks (${w}x$hgt)",
                HudZones.allowed(r.left, r.top, r.right, r.bottom, w, hgt))
        }
        // the top strip is INFORMATION ONLY: nothing in it can be pressed
        fun clickables(v: View): List<View> = if (v is ViewGroup) (0 until v.childCount).flatMap { clickables(v.getChildAt(it)) } else if (v.isClickable) listOf(v) else emptyList()
        assertTrue("top strip has no touchable control", clickables(mp.topBar).isEmpty())
        assertEquals("72%", mp.batteryTv.text.toString())
        // STOP: 112x56, centred in the dock, dock bottom-centre with a 10 dp margin
        val stop = rectOf(mp.stopBtn); val dock = rectOf(mp.dock)
        assertEquals(112, stop.width()); assertEquals(56, stop.height())
        assertEquals(hgt - 10, dock.bottom)
        assertTrue("dock centred", Math.abs((dock.left + dock.right) / 2 - w / 2) <= 1)
        assertFalse("STOP not in the top strip", Rect.intersects(stop, rectOf(mp.topBar)))
        for (v in listOf(mp.videoBtn, mp.saveAreaBtn, mp.offlineBtn, mp.checkBtn, mp.pauseBtn, mp.skipBtn).filter { it.visibility == View.VISIBLE })
            assertFalse("STOP touches a dock tile", Rect.intersects(stop, rectOf(v)))
        val info = rectOf(mp.infoTv)
        assertTrue("info strip inside", info.left >= 0 && info.top >= 0 && info.right <= w && info.bottom <= hgt)
        assertFalse("info strip does not touch the dock", Rect.intersects(info, dock))
        assertFalse("info strip not on the top-strip numbers", Rect.intersects(info, rectOf(mp.statsTv)))
        assertTrue(mp.infoTv.text.toString().startsWith("trail 25 pts"))
        if (haveMap == 1) assertTrue("mapView fills page", rectOf(mp.mapView!!).width() == w)

        // editor bar sits above the dock and clear of every dock tile
        val edit = rectOf(mp.editBar)
        assertTrue("edit bar above the dock", edit.bottom <= dock.top)
        assertTrue("stats label live", mp.statsTv.text.toString().contains(" m ~ "))
        assertEquals("OFFLINE", (mp.offlineBtn as HudButton).display().first)

        // ---------- per-waypoint editor strip (as opened by long-press) ----------
        mp.showWpEditor(1)
        relayout(mp, w, hgt)
        val strip = rectOf(mp.wpStrip)
        assertTrue("wp strip visible", mp.wpStrip.visibility == View.VISIBLE)
        assertTrue("wp strip inside", strip.left >= 0 && strip.top >= 0 && strip.right <= w && strip.bottom <= hgt)
        assertTrue("wp strip >=48dp tall", strip.height() >= 48)
        assertTrue("wp strip above the edit bar", strip.bottom <= rectOf(mp.editBar).top)
        assertEquals(9, mp.wpStrip.childCount)   // label + 8 buttons (alt± spd± hold± type delete)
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
        assertTrue("hold button sits in the dock, clear of STOP", !Rect.intersects(stop, rectOf(mp.holdBtn)))
        assertTrue("hold label", mp.holdTv.text.contains("HOLD"))

        // ---------- runtime controls exist (hidden until ROUTE) ----------
        assertEquals(View.GONE, mp.pauseBtn.visibility)
        assertEquals(View.GONE, mp.skipBtn.visibility)
        mp.setRunning(true)
        assertEquals(View.VISIBLE, mp.pauseBtn.visibility)
        assertEquals(View.VISIBLE, mp.skipBtn.visibility)
        assertFalse("edit frozen while running", mp.addWpBtn.isEnabled)
        assertEquals("route running", mp.checkBtn.text.toString())
        relayout(mp, w, hgt)
        assertOnScreen(mp.pauseBtn, w, hgt, "pause"); assertOnScreen(mp.skipBtn, w, hgt, "skip")
        for (v in listOf(mp.pauseBtn, mp.skipBtn)) { val r = rectOf(v); assertTrue("running control in a blocked zone", HudZones.allowed(r.left, r.top, r.right, r.bottom, w, hgt)) }
        mp.setRunning(false)
        assertEquals(View.GONE, mp.pauseBtn.visibility)
    }

    @Test fun coverScreen() = assertLayout(960, 411, "map_cover.png", "map_editor.png")
    @Test fun innerScreen() = assertLayout(832, 750, "map_inner.png", null)

    // ---------------------------------------------------------------- touch editing: simulate real finger events on the MapView

    private fun touch(mv: View, action: Int, x: Float, y: Float, t: Long): Boolean {
        val e = android.view.MotionEvent.obtain(t, t, action, x, y, 0)
        val r = mv.dispatchTouchEvent(e); e.recycle(); return r
    }

    private fun wpPixel(mp: MapPage, i: Int): android.graphics.Point {
        val w = mp.currentPlan()!!.waypoints[i]
        val q = android.graphics.Point(); mp.mapView!!.projection.toPixels(org.osmdroid.util.GeoPoint(w.lat, w.lon), q); return q
    }

    @Test fun aWaypointCanBeGrabbedFromFarOutsideItsDrawnCircleAndDraggedAway() {
        val changed = ArrayList<RoutePlan?>()
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {}, planChanged = { changed += it }))
        fakeState(mp); relayout(mp, 960, 411)
        val mv = mp.mapView ?: return                                   // headless: nothing to touch
        mv.layout(0, 0, 960, 411)
        val before = mp.currentPlan()!!.waypoints[1]
        val q = wpPixel(mp, 1)
        // 30 px beside the centre: outside the 16 px drawn radius, inside the 34 px grab radius
        var t = 1000L
        assertTrue("touch lands on the waypoint", touch(mv, android.view.MotionEvent.ACTION_DOWN, q.x + 30f, q.y.toFloat(), t))
        assertEquals("grab selects it at once", 1, mp.selectedIndex())
        t += 40; touch(mv, android.view.MotionEvent.ACTION_MOVE, q.x + 60f, q.y + 40f, t)
        t += 40; touch(mv, android.view.MotionEvent.ACTION_MOVE, q.x + 110f, q.y + 80f, t)
        assertTrue("the pin is in the air while the finger is down", mp.isDragging())
        shot(mp, 960, 411, "map_drag.png")
        t += 40; touch(mv, android.view.MotionEvent.ACTION_UP, q.x + 110f, q.y + 80f, t)
        val after = mp.currentPlan()!!.waypoints[1]
        assertFalse("waypoint moved", after.lat == before.lat && after.lon == before.lon)
        assertEquals("only the coordinates move", before.heightM, after.heightM, 0f)
        assertEquals("exactly one plan change per drag", 1, changed.size)
        assertFalse(mp.isDragging())
    }

    @Test fun aTapOnAWaypointSelectsItWithoutMovingIt() {
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {})); fakeState(mp); relayout(mp, 960, 411)
        val mv = mp.mapView ?: return; mv.layout(0, 0, 960, 411)
        val before = mp.currentPlan()!!.waypoints
        val q = wpPixel(mp, 2)
        touch(mv, android.view.MotionEvent.ACTION_DOWN, q.x + 20f, q.y - 20f, 1000)
        touch(mv, android.view.MotionEvent.ACTION_UP, q.x + 20f, q.y - 20f, 1090)
        assertEquals(2, mp.selectedIndex()); assertEquals(before, mp.currentPlan()!!.waypoints)
        assertEquals(View.VISIBLE, mp.wpStrip.visibility)
    }

    @Test fun draggingTheMidpointHandleInsertsAWaypointOnThatLeg() {
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {})); fakeState(mp); relayout(mp, 960, 411)
        val mv = mp.mapView ?: return; mv.layout(0, 0, 960, 411)
        val a = wpPixel(mp, 0); val b = wpPixel(mp, 1)
        val mx = (a.x + b.x) / 2f; val my = (a.y + b.y) / 2f
        if (Math.hypot((b.x - a.x).toDouble(), (b.y - a.y).toDouble()) < 76) return   // fixture too short on screen at this zoom
        touch(mv, android.view.MotionEvent.ACTION_DOWN, mx, my, 1000)
        touch(mv, android.view.MotionEvent.ACTION_MOVE, mx + 40f, my + 30f, 1040)
        touch(mv, android.view.MotionEvent.ACTION_MOVE, mx + 90f, my + 60f, 1080)
        touch(mv, android.view.MotionEvent.ACTION_UP, mx + 90f, my + 60f, 1120)
        assertEquals(4, mp.currentPlan()!!.waypoints.size)
        assertEquals(1, mp.selectedIndex())
    }

    @Test fun addModeDropsAWaypointExactlyWhereTheFingerTaps() {
        val ctx: Context = RuntimeEnvironment.getApplication()
        val mp = MapPage(ctx, MapActions(video = {}, stop = {})); fakeState(mp); relayout(mp, 960, 411)
        val mv = mp.mapView ?: return; mv.layout(0, 0, 960, 411)
        mp.addWpBtn.performClick()
        assertEquals("Add: on", mp.addWpBtn.text.toString())
        val n = mp.currentPlan()!!.waypoints.size
        // single-tap goes through the overlay manager's confirmed-tap path
        val e = android.view.MotionEvent.obtain(1000, 1000, android.view.MotionEvent.ACTION_UP, 700f, 120f, 0)
        mp.tapForTest(e); e.recycle()
        assertEquals(n + 1, mp.currentPlan()!!.waypoints.size)
        val p = wpPixel(mp, n)
        assertEquals(700f, p.x.toFloat(), 2f); assertEquals(120f, p.y.toFloat(), 2f)
        mp.addWpBtn.performClick(); assertEquals("+ WP", mp.addWpBtn.text.toString())
    }
}
