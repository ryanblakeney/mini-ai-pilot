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
 * Lays the FIELD TEST page out at the two fold sizes (density 1). Controller-safe enforcement here:
 *  - the top strip is INFORMATION ONLY (nothing clickable inside it);
 *  - every touchable element starts BELOW the reserved grip strip (top >= TOP_BLOCK_DP);
 *  - STOP is the first touchable element, full width, >= 96 dp, and never overlaps the cards;
 *  - the card RUN buttons are >= 48 dp targets; T2/T3 are gated off until T1 passes, T4 is dead.
 * NOTE (deliberate spec-vs-zone call): v15 pins STOP as FULL WIDTH directly below the grip strip, so STOP
 * alone spans the upper side edges — that is the spec's explicit instruction ("full width") and the pilot's
 * own kill switch; everything else on the page respects the side keep-out the way HudZones.allowed checks it.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class FieldTestPageRenderTest {

    private class FakeHost : FieldHost {
        var gate = false
        override fun linkPresent() = false
        override fun sink() = object : FieldCommandSink {
            override fun sendVel(cmd: VelCmd) = false
            override fun enableControl(done: (Boolean, String) -> Unit) = done(false, "no link")
            override fun disableControl() {}
            override fun log(s: String) {}
        }
        override fun latestTelemetry(): Telemetry? = null
        override fun videoAgeMs() = Long.MAX_VALUE / 4
        override fun videoFrames() = 0L
        override fun vision() = VisionRates(0f, 0f, 0, 0, false, null, Long.MAX_VALUE / 4)
        override fun gimbalCommand(deg: Float, done: (Boolean, String) -> Unit) = done(false, "no gimbal")
        override fun followDesiredM() = 3f
        override fun t1GateFresh() = gate
        override fun onT1Passed() {}
        override fun log(s: String) {}
        override fun onDockStop() {}
        override fun recorderEvent(kind: String, info: String) {}
        override fun navFly() {}
        override fun navMap() {}
    }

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

    private fun relayout(p: FieldTestPage, w: Int, h: Int) {
        p.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        p.layout(0, 0, w, h)
    }

    private fun assertOnScreen(v: View, w: Int, h: Int, name: String) {
        val r = rectOf(v)
        assertTrue("$name ${r.toShortString()} inside ${w}x$h", r.left >= 0 && r.top >= 0 && r.right <= w && r.bottom <= h)
        assertTrue("$name ${r.toShortString()} >=48dp", r.width() >= 48 && r.height() >= 48)
    }

    private fun clickables(v: View): List<View> =
        if (v.visibility != View.VISIBLE) emptyList()
        else if (v is ViewGroup) (0 until v.childCount).flatMap { clickables(v.getChildAt(it)) }
        else if (v.isClickable) listOf(v) else emptyList()

    private fun assertLayout(w: Int, h: Int, png: String) {
        val host = FakeHost()
        val page = FieldTestPage(RuntimeEnvironment.getApplication() as Context, host)
        page.onPageShown()          // starts the guarded engine loop + gating refresh
        relayout(page, w, h)

        // ---- top strip: information only ----
        assertTrue("top strip has no touchable control", clickables(page.topBar).isEmpty())
        assertTrue("status lines live", page.statusRow1.text.contains("FIELD TEST") && page.statusRow2.text.contains("V.STICK"))

        // ---- rule 2: STOP is the FIRST touchable element, full width, >= 96 dp, below the grip strip ----
        val stop = rectOf(page.stopBtn)
        assertTrue("STOP below the grip strip (${HudZones.TOP_BLOCK_DP} dp): $stop", stop.top >= HudZones.TOP_BLOCK_DP)
        assertTrue("STOP >= 96 dp tall", stop.height() >= 96)
        assertTrue("STOP full width", stop.width() >= w - 24)
        assertOnScreen(page.stopBtn, w, h, "STOP")
        for (c in clickables(page).filter { it !== page.stopBtn })
            assertTrue("no clickable thing above STOP: ${(c as? android.widget.Button)?.text ?: c.javaClass.simpleName}", rectOf(c).top >= stop.top)

        // ---- everything touchable clears the grip strip; the cards clear the SIDE keep-out ----
        for (c in clickables(page)) {
            val r = rectOf(c)
            assertTrue("touchable ${r.toShortString()} in the grip strip", r.top >= HudZones.TOP_BLOCK_DP)
            if (c === page.stopBtn) continue
            if (r.bottom <= h)
                assertTrue("control ${r.toShortString()} in a remote-blocked zone (${w}x$h)",
                    HudZones.allowed(r.left, r.top, r.right, r.bottom, w, h))
            else
                // below the fold: reachable only by scrolling; the side keep-out is the invariant that holds
                // at every scroll position (allowed()'s on-screen clause can't apply off the viewport)
                assertTrue("scrolled control ${r.toShortString()} crosses the side keep-out",
                    r.left >= HudZones.SIDE_BLOCK_DP && r.right <= w - HudZones.SIDE_BLOCK_DP)
        }

        // ---- cards: live, gated, and clear of STOP (T1's RUN must be visible without scrolling; the rest
        // are scroll-reachable and only carry the size + side keep-out invariants) ----
        assertFalse("STOP never overlaps the card scroll", Rect.intersects(stop, rectOf(page.cardScroll)))
        assertOnScreen(page.cardT1.runBtn, w, h, "T1 run button")
        for (card in listOf(page.cardT1, page.cardT2, page.cardT3, page.cardT4)) {
            val r = rectOf(card.runBtn)
            assertTrue("run button tall enough", r.height() >= 48)
            assertTrue(card.titleTv.text.isNotEmpty() && card.preTv.text.isNotEmpty())
        }
        assertFalse("T2 locked until T1 passes", page.cardT2.runBtn.isEnabled)
        assertFalse("T3 locked until T1 passes", page.cardT3.runBtn.isEnabled)
        assertFalse("T4 is a disabled placeholder", page.cardT4.runBtn.isEnabled)
        assertTrue(page.cardT4.preTv.text.contains("spec pending", ignoreCase = true))
        assertEquals("RE-ARM hidden unless REVOKED", View.GONE, page.reArmBtn.visibility)
        assertEquals("countdown hidden at rest", View.GONE, page.countdownTv.visibility)

        // with a fresh T1 pass the gate opens
        host.gate = true
        page.onPageShown()
        assertTrue("T2 opens once T1 last-passed", page.cardT2.runBtn.isEnabled)
        assertTrue("T3 opens once T1 last-passed", page.cardT3.runBtn.isEnabled)

        shot(page, w, h, png)
        page.onPageHidden()          // stop the guarded engine loop before the test ends
    }

    private fun shot(p: FieldTestPage, w: Int, h: Int, png: String) {
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots")
        dir.mkdirs()
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        bmp.eraseColor(Color.BLACK)
        p.draw(Canvas(bmp))
        FileOutputStream(File(dir, png)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("screenshot written", File(dir, png).length() > 1000)
    }

    @Test fun coverScreen() = assertLayout(960, 411, "field_cover.png")
    @Test fun innerScreen() = assertLayout(832, 750, "field_inner.png")
}
