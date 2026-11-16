package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry

import android.app.Application
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.view.View
import android.widget.FrameLayout
import android.widget.ImageView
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
 * Renders the tactical HUD over a simulator frame inside the full Fly HUD, at both Fold 7 screen sizes, for the
 * look review (docs/screenshots/tac_*.png). Data is a MOCK state (target = the sim's cyan cone, telemetry invented);
 * the point is layout and legibility. Also checks the layer never takes touches.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class TacticalHudRenderTest {
    private val now = 1_000_000L

    private fun actions() = HudActions(
        engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
        follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
        calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {}
    )

    private fun tele(n: Double, e: Double, yaw: Double) = Telemetry(
        tMs = now, source = "test", pitch = -2.0, roll = 1.0, yaw = yaw,
        lat = 30.0 + n / 111_320.0, lon = -90.0 + e / (111_320.0 * Math.cos(Math.toRadians(30.0))), altM = 8.4,
        velN = 1.2, velE = 0.6, velD = -0.3, batteryPct = 64, gimbalPitch = -10.0, flying = true, sats = 15,
        homeLat = 30.0, homeLon = -90.0, homeSet = true)

    private fun render(w: Int, h: Int, name: String, lost: Boolean) {
        val ctx = RuntimeEnvironment.getApplication()
        val video = FrameLayout(ctx)
        val bg = javaClass.classLoader!!.getResourceAsStream("hud_bg_sim.jpg").use { BitmapFactory.decodeStream(it) }
        video.setBackgroundColor(Color.BLACK)
        val fit = AspectFit(ctx, AspectFit.ASPECT)      // same container the app uses: the picture keeps 16:9 on both Fold screens
        fit.addView(ImageView(ctx).apply { setImageBitmap(bg); scaleType = ImageView.ScaleType.FIT_XY }, FrameLayout.LayoutParams(-1, -1))
        video.addView(fit, FrameLayout.LayoutParams(-1, -1))
        val tac = TacticalHud(ctx)
        video.addView(tac, FrameLayout.LayoutParams(-1, -1))
        val hud = FlyHud(ctx, actions()); hud.setVideo(video)
        // a short flown track out from home, then the current state
        for (k in 0..20) tac.onTelemetry(tele(k * 0.9, k * 0.5, 30.0 + k))
        tac.onTelemetry(tele(19.0, 10.5, 52.0))
        val cone = Det(0, 0.91f, 0.619f, 0.288f, 0.666f, 0.375f)
        val tr = Track(3, 0, cone, now - 9000, if (lost) now - 3200 else now).apply {
            rangeM = 14.6f; vx = 0.035f; vy = 0.006f; hits = 42; lostMs = if (lost) 3200 else 0; exitSide = if (lost) 1f else 0f
        }
        tac.tracks = listOf(tr); tac.targetId = 3; tac.following = true; tac.fenceM = 40f; tac.nowMs = now
        hud.statusTv.text = "DJI: connected"; hud.batteryTv.text = "64%"; hud.satsTv.text = "GPS 15"; hud.signalTv.text = "VIDEO"
        hud.telemTv.text = "H 8.4m   D 22m   H.S. 1.3   V.S. +0.3"
        hud.engageBtn.text = "ENGAGED: FOLLOW"
        hud.setAnnunciation(HudState.annunciate(true, true, Mode.FOLLOW, false, false, false))
        hud.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, w, h)
        assertFalse("tactical HUD must never take touches", tac.isClickable)
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots"); dir.mkdirs()
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888); bmp.eraseColor(Color.BLACK)
        hud.draw(Canvas(bmp))
        FileOutputStream(File(dir, name)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue(File(dir, name).length() > 10_000)
        if (!lost) {
            // alignment, not just "something was drawn": the LOCKED bracket must land on the box's fitted-rect corner.
            // The bracket stroke is lockCol rgb(40,230,140); the sim's cyan cone behind it has blue 255, so a tight
            // green-only window around the expected top-left can only pass if HUD and picture share the one AspectFit rect.
            val fr = AspectFit.rect(w, h, AspectFit.ASPECT)
            val ex = Math.round(fr[0] + cone.x1 * fr[2]); val ey = Math.round(fr[1] + cone.y1 * fr[3])
            var stroke = false
            for (dy in -3..3) for (dx in -3..3) {
                val px = bmp.getPixel((ex + dx).coerceIn(0, w - 1), (ey + dy).coerceIn(0, h - 1))
                if (Color.red(px) in 0..120 && Color.green(px) > 160 && Color.blue(px) in 60..210) stroke = true
            }
            assertTrue("target bracket must land within 3 px of the fitted-picture corner ($ex,$ey)", stroke)
        }
    }

    @Test fun coverFollowing() = render(960, 411, "tac_cover.png", lost = false)
    @Test fun innerFollowing() = render(832, 750, "tac_inner.png", lost = false)
    @Test fun coverTargetLost() = render(960, 411, "tac_cover_lost.png", lost = true)
}
