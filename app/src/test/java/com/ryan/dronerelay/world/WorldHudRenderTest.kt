package com.ryan.dronerelay.world

import android.app.Application
import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Rect
import android.view.View
import android.widget.FrameLayout
import android.widget.ImageView
import com.ryan.dronerelay.AspectFit
import com.ryan.dronerelay.FlyHud
import com.ryan.dronerelay.HudActions
import com.ryan.dronerelay.HudZones
import com.ryan.dronerelay.WorldCoordinator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File
import java.io.FileOutputStream

/**
 * In-HUD V3 mockups (APPVIZ decision 6): the real FlyHud with a stand-in camera frame + the real
 * WorldCoordinator on the deterministic raster path (WorldCoordinator.forceRaster), fed by the bundled
 * replay fixture through the real WorldReplayDriver with a fake clock. Renders docs/screenshots/
 * world_{split_inner,overlay_cover,paths_hud}.png and asserts real voxel content landed (not black),
 * the geometry of decision 6, and that toggling OFF restores the plain video render pixel-for-pixel.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class WorldHudRenderTest {
    private var fakeNs = 0L

    private val isBackground = { r: Int, g: Int, b: Int -> r <= 5 && g <= 5 && b <= 7 }
    private val isGreenPath = { r: Int, g: Int, b: Int -> r in 0..115 && g >= 185 && b in 35..150 }
    private val isOrangePath = { r: Int, g: Int, b: Int -> r >= 205 && g in 95..190 && b <= 100 }

    private class Rig(val ctx: Context, val hud: FlyHud, val coord: WorldCoordinator)

    private fun rig(w: Int, h: Int): Rig {
        WorldCoordinator.forceRaster = true
        val ctx = RuntimeEnvironment.getApplication()
        val video = FrameLayout(ctx).apply { setBackgroundColor(Color.BLACK) }
        val bg = javaClass.classLoader!!.getResourceAsStream("hud_bg_sim.jpg").use { BitmapFactory.decodeStream(it) }
        val fit = AspectFit(ctx, AspectFit.ASPECT)      // the app's own 16:9 letterbox container
        fit.addView(ImageView(ctx).apply { setImageBitmap(bg); scaleType = ImageView.ScaleType.FIT_XY }, FrameLayout.LayoutParams(-1, -1))
        video.addView(fit, FrameLayout.LayoutParams(-1, -1))
        lateinit var coord: WorldCoordinator
        val hud = FlyHud(ctx, HudActions(
            engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
            follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
            calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {},
            world = { coord.toggle() }))
        hud.setVideo(video)
        val prefs = ctx.getSharedPreferences("worldhudtest", Context.MODE_PRIVATE)
        prefs.edit().putBoolean(WorldCoordinator.PREF_REPLAY, true).apply()
        coord = WorldCoordinator(ctx, hud, prefs,
            batteryPct = { 100 }, thermalStatus = { 0 }, pilotSlipMs = { null }, nanoTime = { fakeNs })
        measure(hud, w, h)
        return Rig(ctx, hud, coord)
    }

    private fun measure(hud: FlyHud, w: Int, h: Int) {
        hud.requestLayout()
        hud.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, w, h)
    }

    private fun rectOf(v: View): Rect {
        var x = 0; var y = 0; var cur: View? = v
        while (cur != null) { x += cur.left + cur.translationX.toInt(); y += cur.top + cur.translationY.toInt(); cur = cur.parent as? View }
        return Rect(x, y, x + v.width, y + v.height)
    }

    /** Drive the replay driver (fake clock) to the frame whose log time is nearest [tMs] and hand it to the panel. */
    private fun driveTo(coord: WorldCoordinator, tMs: Long): WorldSnapshot {
        val frames = coord.frames!!
        val target = frames.last { it.tMs <= tMs }
        coord.stepReplayForTest()                 // first step pins the replay origin at the current clock
        fakeNs = tMs * 1_000_000L
        coord.stepReplayForTest()
        return target
    }

    private fun chaseCam(view: WorldView, snap: WorldSnapshot, orbitDeg: Double = 0.0, dist: Double = 16.0) {
        view.sceneForTest()                       // poll the bus so the chase snap sees the fed pose
        view.cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(snap.pose.quatWxyz))
        view.cam.focusOn(snap.pose.pos)
        if (orbitDeg != 0.0) view.cam.orbit(orbitDeg, -15.0)
        view.cam.distM = dist
        view.sceneForTest()
    }

    private fun save(bmp: Bitmap, name: String) {
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots"); dir.mkdirs()
        FileOutputStream(File(dir, name)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("$name written", File(dir, name).length() > 5_000)
    }

    private fun count(bmp: Bitmap, window: (Int, Int, Int) -> Boolean): Int = count(bmp, null, window)

    private fun count(bmp: Bitmap, region: Rect? = null, window: (Int, Int, Int) -> Boolean): Int {
        val x0 = region?.left ?: 0; val x1 = region?.right ?: bmp.width
        val y0 = region?.top ?: 0; val y1 = region?.bottom ?: bmp.height
        var n = 0
        for (y in y0 until y1) {
            val row = IntArray(x1 - x0)
            bmp.getPixels(row, 0, x1 - x0, x0, y, x1 - x0, 1)
            for (px in row) if (window(Color.red(px), Color.green(px), Color.blue(px))) n++
        }
        return n
    }

    private fun render(hud: FlyHud, w: Int, h: Int): Bitmap {
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888); bmp.eraseColor(Color.BLACK)
        hud.draw(Canvas(bmp)); return bmp
    }

    @Test fun worldSplitInner() {
        val r = rig(832, 750); val hud = r.hud; val coord = r.coord
        hud.worldBtn.performClick()
        assertTrue("tile shows the ON state", hud.worldOn)
        assertEquals("World: ON", hud.worldBtn.text.toString())
        measure(hud, 832, 750)
        val frames = coord.frames!!
        val mid = frames.maxByOrNull { it.voxels.occ.size }!!          // the mid-run, heavily-occupied frame
        driveTo(coord, mid.tMs)
        val view = coord.worldView!!
        chaseCam(view, mid)
        // decision 6 geometry: split — world right half, video shrunk to the left half
        val vr = rectOf(view)
        assertEquals("world panel starts at the mid-line", 416, vr.left)
        assertEquals(832, vr.right)
        assertEquals("video holds the left half", 416, hud.getChildAt(0).width)
        val bmp = render(hud, 832, 750)
        save(bmp, "world_split_inner.png")
        val colored = count(bmp, Rect(416, 0, 832, 750)) { r, g, b -> !isBackground(r, g, b) }
        assertTrue("right half needs >= 1500 coloured non-background px (real voxel content), got $colored", colored >= 1500)
    }

    @Test fun worldOverlayCover() {
        val r = rig(960, 411); val hud = r.hud; val coord = r.coord
        hud.worldBtn.performClick()
        measure(hud, 960, 411)
        val frames = coord.frames!!
        val mid = frames.maxByOrNull { it.voxels.occ.size }!!
        driveTo(coord, mid.tMs)
        val view = coord.worldView!!
        chaseCam(view, mid)
        val pr = rectOf(view)
        // overlay: ~38 % wide, bottom-left, clear of BOTH the dock and the remote grip strip
        assertTrue("panel ~38% of screen width (${pr.width()})", pr.width() in 330..400)
        assertTrue("panel sits below the grip strip (top ${pr.top} >= ${HudZones.TOP_BLOCK_DP})", pr.top >= HudZones.TOP_BLOCK_DP)
        assertFalse("panel never overlaps the dock", Rect.intersects(pr, rectOf(hud.dock)))
        assertTrue("inside screen", pr.left >= 0 && pr.bottom <= 411)
        assertEquals("video stays full width on the cover screen", 960, hud.getChildAt(0).width)
        val bmp = render(hud, 960, 411)
        save(bmp, "world_overlay_cover.png")
        val colored = count(bmp, pr) { r, g, b -> !isBackground(r, g, b) }
        assertTrue("overlay panel needs >= 600 coloured px, got $colored", colored >= 600)
    }

    @Test fun worldPathsHud() {
        val r = rig(832, 750); val hud = r.hud; val coord = r.coord
        hud.worldBtn.performClick()
        measure(hud, 832, 750)
        val frames = coord.frames!!
        driveTo(coord, frames.last().tMs)          // one clock jump publishes the whole log; the last paths frame wins
        val last = frames.last()
        assertTrue("fixture's last frame carries paths", last.paths != null)
        val view = coord.worldView!!
        chaseCam(view, last, orbitDeg = 56.0, dist = 9.0)   // toward the explored frontier (same recipe as WorldRenderTest)
        val bmp = render(hud, 832, 750)
        save(bmp, "world_paths_hud.png")
        val green = count(bmp, isGreenPath)
        val orange = count(bmp, isOrangePath)
        println("[world-perf] hud paths green=$green orange=$orange")
        assertTrue("chosen-path green px > 100, got $green", green > 100)
        assertTrue("backup-path orange px > 100, got $orange", orange > 100)
    }

    @Test fun toggleOffRestoresPlainVideoLayoutPixelPerfect() {
        val r = rig(832, 750); val hud = r.hud; val coord = r.coord
        val offBefore = render(hud, 832, 750)
        hud.worldBtn.performClick()
        driveTo(coord, coord.frames!!.maxByOrNull { it.voxels.occ.size }!!.tMs)
        measure(hud, 832, 750)
        val on = render(hud, 832, 750)
        hud.worldBtn.performClick()
        assertFalse(hud.worldOn)
        measure(hud, 832, 750)
        val offAfter = render(hud, 832, 750)
        // world ON really changed the frame ...
        var onDiff = 0
        for (y in 0 until 750 step 7) for (x in 0 until 832 step 7) if (on.getPixel(x, y) != offBefore.getPixel(x, y)) onDiff++
        assertTrue("world ON must visibly change the HUD, diffs=$onDiff", onDiff > 100)
        // ... and OFF restores the no-world render exactly (one World tile aside is unchanged either way)
        var diff = 0
        for (y in 0 until 750) for (x in 0 until 832) if (offAfter.getPixel(x, y) != offBefore.getPixel(x, y)) diff++
        assertEquals("toggling back OFF must be pixel-identical to the fresh no-world render", 0, diff)
    }
}
