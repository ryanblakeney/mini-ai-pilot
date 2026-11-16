package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Rect
import android.view.View
import android.widget.ScrollView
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
 * REC-1: the settings panel on the Fold-7 cover screen (~954x415dp) is taller than the visible
 * fold, so the new "Rec frames: off" row sits below it in a plain panel screenshot. This test
 * opens the panel, scrolls its ScrollView until panelRecFramesBtn is fully inside the panel
 * viewport (asserted programmatically, so the PNG provably shows the row), then writes
 * rec1_panel_cover.png / rec1_panel_inner.png via the same View.draw -> Canvas -> Bitmap -> PNG
 * path as HudRenderTest (NATIVE graphics mode is required; LEGACY drawing is a no-op stub).
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class RecFramesPanelRenderTest {
    private fun stubActions() = HudActions(
        engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
        follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
        calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {}
    )

    /**
     * Same as HudRenderTest.rectOf (accumulate left/top + translation up to the HUD root because
     * getLocationOnScreen ignores the detached parent chain) but also subtracts each ancestor's
     * scrollX/scrollY so children of the panel's ScrollView report their SCROLLED on-screen pos.
     */
    private fun rectOf(v: View): Rect {
        var x = 0; var y = 0
        var cur: View? = v
        while (cur != null) {
            x += cur.left + cur.translationX.toInt() - cur.scrollX
            y += cur.top + cur.translationY.toInt() - cur.scrollY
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
        h.telemTv.text = "H 12.4m   D 134m   H.S. 1.8   V.S. -0.4"
        h.diagTv.text = "PC: connected   link: USB   v0.7.0"
        h.panelTelemTv.text = "alt 12.4 m  v(N,E,D) 0.2 -1.8 0.4  yaw 210  batt 72%  gimbal 0  sats 14  FLYING RTH"
        h.logTv.text = "12:00:01 engaged\n12:00:04 target: person #3"
    }

    /** panelScroll is a local in FlyHud's init, so find it in the panel's view tree. */
    private fun findScroll(v: View): ScrollView {
        if (v is ScrollView) return v
        if (v is android.view.ViewGroup) {
            for (i in 0 until v.childCount) {
                val s = findScrollOrNull(v.getChildAt(i))
                if (s != null) return s
            }
        }
        throw AssertionError("no ScrollView inside panel")
    }

    private fun findScrollOrNull(v: View): ScrollView? {
        if (v is ScrollView) return v
        if (v is android.view.ViewGroup) {
            for (i in 0 until v.childCount) {
                val s = findScrollOrNull(v.getChildAt(i))
                if (s != null) return s
            }
        }
        return null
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

    private fun assertRecFramesScrolledIntoView(w: Int, hgt: Int, png: String) {
        val hud = build(RuntimeEnvironment.getApplication(), w, hgt)
        fakeState(hud)
        hud.openPanel(animate = false)
        // re-measure: the panel was GONE during build(), so it needs a fresh measure for real sizes
        hud.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(hgt, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, w, hgt)

        val scroll = findScroll(hud.panel)
        val btn = hud.panelRecFramesBtn
        assertEquals("Rec frames: off", btn.text.toString())

        val panelBefore = rectOf(hud.panel)
        val btnBefore = rectOf(btn)
        assertTrue("panel content taller than fold, so Rec frames row starts below the fold (${btnBefore.toShortString()} vs panel ${panelBefore.toShortString()})",
            btnBefore.bottom > panelBefore.bottom)

        // scroll the Rec frames row to the middle of the ScrollView's viewport.
        // btn.top is relative to its panelRow, not the scroll content — accumulate the offset
        // inside the ScrollView's child (pre-scroll, so rectOf's scrollY subtraction is a no-op).
        val btnTopInContent = rectOf(btn).top - rectOf(scroll.getChildAt(0)).top
        scroll.scrollTo(0, maxOf(0, btnTopInContent - (scroll.height - btn.height) / 2))
        assertTrue("scroll actually moved (range=${scroll.getChildAt(0).height - scroll.height} viewport=${scroll.height})", scroll.scrollY > 0)

        val panel = rectOf(hud.panel)
        val r = rectOf(btn)
        assertTrue("Rec frames row fully inside panel vertically after scroll: btn ${r.toShortString()} panel ${panel.toShortString()}",
            r.top >= panel.top && r.bottom <= panel.bottom)
        assertTrue("Rec frames row inside panel horizontally: btn ${r.toShortString()} panel ${panel.toShortString()}",
            r.left >= panel.left && r.right <= panel.right)

        shot(hud, w, hgt, png)
    }

    // Fold-7 landscape at density 1 (1 px == 1 dp): cover ~954x415dp, inner ~1020x394dp.
    @Test fun coverScreenPanelScrolledToRecFrames() = assertRecFramesScrolledIntoView(954, 415, "rec1_panel_cover.png")
    @Test fun innerScreenPanelScrolledToRecFrames() = assertRecFramesScrolledIntoView(1020, 394, "rec1_panel_inner.png")
}
