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
 * Lays out the DJI Fly-style HUD at two Fold-7-ish landscape sizes (density 1 so 1 px == 1 dp):
 * cover screen ~954x415dp and inner screen ~1020x394dp. Asserts every control is on screen, >=48dp,
 * and that STOP never collides with the button columns, telemetry strip, top bar or the open panel.
 * Renders real screenshots (View.draw -> Canvas -> Bitmap -> PNG) into docs/screenshots/.
 * NATIVE graphics mode is REQUIRED for the screenshots: in Robolectric's default LEGACY mode view
 * drawing is a no-op stub, so the PNGs would be empty.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class HudRenderTest {
    private fun stubActions() = HudActions(
        engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
        follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
        calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {}, world = {}
    )

    private fun rectOf(v: View): Rect {
        // Robolectric's getLocationOnScreen ignores the (detached) parent chain, so accumulate
        // left/top (+ translation) up to the HUD root. Same rect the on-screen view would report.
        var x = 0; var y = 0
        var cur: View? = v
        while (cur != null) {
            x += cur.left + cur.translationX.toInt()
            y += cur.top + cur.translationY.toInt()
            cur = cur.parent as? View
        }
        return Rect(x, y, x + v.width, y + v.height)
    }

    private fun build(ctx: Context, w: Int, h: Int): FlyHud {
        val hud = FlyHud(ctx, stubActions())
        hud.setVideo(View(ctx).apply { setBackgroundColor(Color.rgb(40, 60, 40)) })
        hud.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, w, h)
        return hud
    }

    private fun fakeState(h: FlyHud) {
        h.statusTv.text = "USB: connected"
        h.batteryTv.text = "72%"; h.satsTv.text = "GPS 14"; h.signalTv.text = "VIDEO"
        h.recDotTv.visibility = View.VISIBLE
        h.engageBtn.text = "ENGAGED: HOLD"
        h.rthBtn.text = "Cancel return"
        h.telemTv.text = "H 12.4m   D 134m   H.S. 1.8   V.S. -0.4"
        h.diagTv.text = "PC: connected   link: USB   v0.7.0"
        h.panelTelemTv.text = "alt 12.4 m  v(N,E,D) 0.2 -1.8 0.4  yaw 210  batt 72%  gimbal 0  sats 14  FLYING RTH"
        h.logTv.text = "12:00:01 engaged\n12:00:04 target: person #3"
        h.setAnnunciation(HudState.annunciate(true, true, Mode.FOLLOW, false, false, false))
        h.setAlerts(listOf(HudAlert(AlertLevel.WARN, "BATTERY 32%"), HudAlert(AlertLevel.WARN, "WEAK GPS · 8 sats")))
    }

    private fun shot(h: FlyHud, w: Int, hgt: Int, name: String) {
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots")
        dir.mkdirs()
        val bmp = Bitmap.createBitmap(w, hgt, Bitmap.Config.ARGB_8888)
        bmp.eraseColor(Color.BLACK)
        h.draw(Canvas(bmp))
        FileOutputStream(File(dir, name)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("screenshot written", File(dir, name).length() > 1000)
    }

    private fun assertLayout(w: Int, hgt: Int, png: String, panelOpen: Boolean, popupOpen: Boolean) {
        val hud = build(RuntimeEnvironment.getApplication(), w, hgt)
        fakeState(hud)
        if (popupOpen) hud.toggleFollowPopup()
        if (panelOpen) hud.openPanel(animate = false)
        // re-measure: the popup/panel were GONE during build(), so they need a fresh measure to get real sizes
        hud.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(hgt, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, w, hgt)

        val core = listOf(hud.engageBtn, hud.takeoffBtn, hud.landBtn, hud.rthBtn, hud.recBtn, hud.trackBtn, hud.followBtn, hud.scanBtn, hud.gearBtn, hud.stopBtn)
        for (v in core) {
            val r = rectOf(v)
            assertTrue("control ${r.toShortString()} inside ${w}x$hgt", r.left >= 0 && r.top >= 0 && r.right <= w && r.bottom <= hgt)
            assertTrue("control ${r.toShortString()} is >=48dp (${r.width()}x${r.height()})", r.width() >= 48 && r.height() >= 48)
        }
        // APP-VIZ V3: the World tile sits INSIDE the dock group and obeys the HudZones grip rules like its siblings.
        run {
            val wr = rectOf(hud.worldBtn)
            val dock = rectOf(hud.dock)
            assertTrue("World tile sits in the dock bounds ($wr vs dock ${dock.toShortString()})", dock.contains(wr))
            assertTrue("World tile >=48dp (${wr.width()}x${wr.height()})", wr.width() >= 48 && wr.height() >= 48)
            assertTrue("World tile clear of the remote grip", HudZones.allowed(wr.left, wr.top, wr.right, wr.bottom, w, hgt))
            assertFalse("World tile never touches STOP", Rect.intersects(wr, rectOf(hud.stopBtn)))
        }
        // Ryan 2026-11-13: the Mavic Mini remote grips the phone along its top edge. Nothing touchable may sit in the top
        // strip, the top corners or the upper side edges (HudZones). Covers the dock, the follow chips and the panel's Close.
        val touchables = core + listOf(hud.mapBtn, hud.worldBtn) +
            (if (popupOpen) (0 until hud.followPopup.childCount).map { hud.followPopup.getChildAt(it) }.filterIsInstance<android.widget.Button>() else emptyList()) +
            (if (panelOpen) listOf(hud.panelCloseBtn) else emptyList())
        for (v in touchables) {
            val r = rectOf(v)
            assertTrue("${(v as? android.widget.TextView)?.text} at ${r.toShortString()} is in a zone the remote blocks (${w}x$hgt)",
                HudZones.allowed(r.left, r.top, r.right, r.bottom, w, hgt))
        }
        val stop = rectOf(hud.stopBtn)
        // the who-is-flying pill and alert banner must never sit on a button column, the top bar or STOP
        for (v in listOf(hud.modePill, hud.alertTv)) {
            val r = rectOf(v)
            assertTrue("${'$'}{v.javaClass.simpleName} inside", r.left >= 0 && r.top >= 0 && r.right <= w && r.bottom <= hgt)
            for (b in listOf(hud.leftCol, hud.rightCol, hud.topBar, hud.stopBtn) + (if (popupOpen) listOf(hud.followPopup) else emptyList()))
                assertFalse("pill/alert overlaps a control", Rect.intersects(r, rectOf(b)))
        }
        for (b in listOf(hud.mapBtn, hud.gearBtn) + (0 until hud.leftCol.childCount).map { hud.leftCol.getChildAt(it) } + (0 until hud.rightCol.childCount).map { hud.rightCol.getChildAt(it) })
            assertFalse("STOP touches a dock button", Rect.intersects(stop, rectOf(b)))
        val blockers = listOf(hud.leftCol, hud.rightCol, hud.telemTv, hud.topBar) +
            (if (popupOpen) listOf(hud.followPopup) else emptyList()) +
            (if (panelOpen) listOf(hud.panel) else emptyList())
        for (b in blockers) assertFalse("STOP overlaps ${b.javaClass.simpleName}", Rect.intersects(stop, rectOf(b)))
        if (popupOpen) {
            val p = rectOf(hud.followPopup)
            assertTrue("popup inside", p.left >= 0 && p.top >= 0 && p.right <= w && p.bottom <= hgt)
        }
        if (panelOpen) {
            val p = rectOf(hud.panel)
            assertTrue("panel inside", p.left >= 0 && p.top >= 0 && p.right <= w && p.bottom <= hgt)
        }
        shot(hud, w, hgt, png)
    }

    // Galaxy Z Fold 7 (SM-F966U1), landscape, default display size: cover 2520x1080 px and inner ~2184x1968 px at
    // ~2.625 density -> cover ~960x411 dp, inner ~832x750 dp (nearly square). The old 1020x394 'inner' was wrong.
    @Test fun coverScreen() = assertLayout(960, 411, "hud_cover.png", panelOpen = false, popupOpen = false)
    @Test fun innerScreen() = assertLayout(832, 750, "hud_inner.png", panelOpen = false, popupOpen = false)
    @Test fun coverScreenPanelOpen() = assertLayout(960, 411, "hud_cover_panel.png", panelOpen = true, popupOpen = false)
    @Test fun innerScreenFollowPopup() = assertLayout(832, 750, "hud_inner_follow.png", panelOpen = false, popupOpen = true)
    @Test fun coverScreenFollowPopup() = assertLayout(960, 411, "hud_cover_follow.png", panelOpen = false, popupOpen = true)

    @Test fun mapButtonOnScreenNotColliding() {
        val hud = build(RuntimeEnvironment.getApplication(), 960, 411)
        val m = rectOf(hud.mapBtn)
        assertTrue("map button on screen", m.left >= 0 && m.top >= 0 && m.right <= 960 && m.bottom <= 411)
        assertTrue("map button >=48dp (${m.width()}x${m.height()})", m.width() >= 48 && m.height() >= 48)
        assertFalse("map button does not collide with gear", Rect.intersects(m, rectOf(hud.gearBtn)))
        assertFalse("map button does not collide with STOP", Rect.intersects(m, rectOf(hud.stopBtn)))
    }
}
