package com.ryan.dronerelay.world

import android.app.Application
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.view.View
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File
import java.io.FileOutputStream
import kotlin.math.abs

/**
 * Renders the world view through [WorldView]'s deterministic raster path at both Fold 7
 * sizes for the look review (docs/screenshots/world_*.png), pattern copied from
 * TacticalHudRenderTest (Robolectric NATIVE graphics). Data is the bundled replay fixture
 * pushed through the real [WorldScene]; the camera uses the chase cam (double-tap
 * snapBehind from the snapshot pose) + one extra orbit: in this log the occupied mass
 * rides ABOVE the drone's altitude, so a straight +30 deg chase pitch frames empty ground
 * (zero of the 3000 cubes' faces land on screen). QC fix: pitch up (-95 deg orbit =>
 * -65 deg elevation) so the mass fills the panel as SOLID massing, matching the VIZ-1
 * laptop render, which frames the same mass from its side. The paths shot orbits toward
 * the unknown-frontier shell (~56 deg off the body heading, near-horizontal depression).
 *
 * Also the 5 ms budget evidence: prints the median raster render ms over 100 renders of a
 * 3000-cube frame (sable number, report honestly).
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], application = Application::class, qualifiers = "land")
class WorldRenderTest {

    private val frames: List<WorldSnapshot> by lazy { readAllFrames() }

    private fun makeView(w: Int, h: Int): Pair<WorldView, Bitmap> {
        val ctx = RuntimeEnvironment.getApplication()
        val view = WorldView(ctx, forceRaster = true)
        view.measure(
            View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY),
            View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY)
        )
        view.layout(0, 0, w, h)
        val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        return Pair(view, bmp)
    }

    private fun save(bmp: Bitmap, name: String) {
        val dir = File(System.getProperty("screenshots.dir") ?: "docs/screenshots")
        dir.mkdirs()
        FileOutputStream(File(dir, name)).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        assertTrue("$name written", File(dir, name).length() > 5_000)
        println("[world-perf] wrote ${File(dir, name).absolutePath}")
    }

    /** chase cam on [snap], orbiting/pitching per the shot recipe. */
    private fun chaseCam(snap: WorldSnapshot): OrbitCam {
        val cam = OrbitCam()
        cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(snap.pose.quatWxyz))
        cam.focusOn(snap.pose.pos)
        return cam
    }

    private fun count(bmp: Bitmap, window: (Int, Int, Int) -> Boolean): Int {
        var n = 0
        for (y in 0 until bmp.height) {
            val row = IntArray(bmp.width)
            bmp.getPixels(row, 0, bmp.width, 0, y, bmp.width, 1)
            for (px in row) {
                if (window(Color.red(px), Color.green(px), Color.blue(px))) n++
            }
        }
        return n
    }

    private val isBackground = { r: Int, g: Int, b: Int -> r <= 5 && g <= 5 && b <= 7 }
    private val isGreenPath = { r: Int, g: Int, b: Int -> r in 0..115 && g >= 185 && b in 35..150 }
    private val isOrangePath = { r: Int, g: Int, b: Int -> r >= 205 && g in 95..190 && b <= 100 }
    private val isWireGrey = { r: Int, g: Int, b: Int -> r >= 85 && r <= 190 && abs(r - g) <= 4 && b >= r && b - r <= 16 }
    private val isWhiteish = { r: Int, g: Int, b: Int -> r >= 235 && g >= 235 && b >= 235 }

    /** slate/steel-blue LOW ramp tier (the family the old shrinking window never showed). */
    private val isLowTierBlue = { r: Int, g: Int, b: Int ->
        r >= 20 && g >= r && b >= g + 15 && b >= 60 && r + g + b > 90
    }
    private val isBright = { r: Int, g: Int, b: Int -> r + g + b > 90 }

    @Test fun innerMidRunFrame() {
        val (view, bmp) = makeView(832, 750)
        // "mid-run frame with lots of occupied cells": the most-occupied frame of the log.
        // The scene is driven like a real replay session — every frame 0..13 is built — so
        // the widening-only colour window carries the whole session's z span into this frame
        // (that is what lands the low voxels in the slate/steel tier, matching VIZ-1).
        val mid = frames[13]
        assertTrue(mid.voxels.occ.size / 3 >= 2000)
        for (f0 in frames.take(14)) {
            view.feed.publish(f0)
            view.sceneForTest()
        }
        view.cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(mid.pose.quatWxyz))
        view.cam.focusOn(mid.pose.pos)
        view.cam.orbit(0.0, -95.0)   // pitch up (-65 deg elevation) to frame the voxel mass
        view.cam.distM = 16.0
        val frame = view.sceneForTest()
        assertTrue(frame != null)
        view.renderFrameForTest(Canvas(bmp))
        save(bmp, "world_inner.png")

        // post-QC-fix bar: min-size faces make the mass read solid (VIZ-1 parity)
        val colored = count(bmp) { r, g, b -> !isBackground(r, g, b) }
        assertTrue("world_inner needs > 8000 non-background px, got $colored", colored > 8000)
        val bright = count(bmp, isBright)
        assertTrue("world_inner needs > 8000 bright (RGB-sum>90) px, got $bright", bright > 8000)
        val slate = count(bmp, isLowTierBlue)
        assertTrue("slate/steel-blue LOW ramp tier needs > 500 px, got $slate", slate > 500)
        val white = count(bmp, isWhiteish)
        assertTrue("white drone marker window >= 20 px, got $white", white >= 20)
        println("[world-perf] inner colored=$colored bright=$bright slate=$slate white=$white")
    }

    @Test fun coverMidRunFrame() {
        val (view, bmp) = makeView(960, 411)
        val mid = frames[13]
        for (f0 in frames.take(14)) {
            view.feed.publish(f0)
            view.sceneForTest()
        }
        view.cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(mid.pose.quatWxyz))
        view.cam.focusOn(mid.pose.pos)
        view.cam.orbit(0.0, -95.0)   // pitch up toward the voxel mass (see innerMidRunFrame)
        view.cam.distM = 16.0
        assertTrue(view.sceneForTest() != null)
        view.renderFrameForTest(Canvas(bmp))
        save(bmp, "world_cover.png")
        val colored = count(bmp) { r, g, b -> !isBackground(r, g, b) }
        assertTrue("cover needs > 8000 non-background px, got $colored", colored > 8000)
        val slate = count(bmp, isLowTierBlue)
        assertTrue("cover slate/steel-blue low tier > 500 px, got $slate", slate > 500)
        println("[world-perf] cover colored=$colored slate=$slate")
    }

    @Test fun lastFramePathsAndFrontier() {
        val (view, bmp) = makeView(832, 750)
        // build the scene through every frame first (trail + widening-only colour window history)
        for (f in frames) {
            view.feed.publish(f)
            view.sceneForTest()
        }
        val last = frames.last()
        view.feed.publish(last)
        // chase snap, then orbit toward the explored frontier (~55 deg off heading)
        view.cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(last.pose.quatWxyz))
        view.cam.focusOn(last.pose.pos)
        view.cam.orbit(56.0, -15.0)
        view.cam.distM = 9.0
        assertTrue(view.sceneForTest() != null)
        view.renderFrameForTest(Canvas(bmp))
        save(bmp, "world_paths.png")

        val green = count(bmp, isGreenPath)
        val orange = count(bmp, isOrangePath)
        val grey = count(bmp, isWireGrey)
        val bg = count(bmp, isBackground)
        val total = bmp.width * bmp.height
        println("[world-perf] paths green=$green orange=$orange grey=$grey bg%=${100.0 * bg / total}")
        assertTrue("chosen-path green px > 500, got $green", green > 500)
        // the trail (QC fix 3: now >= 3 px visible) lies on top and overlaps a stretch of the
        // backup path, so the orange bar is a bit lower than the pre-QC render (was ~375).
        assertTrue("backup-path orange px > 250, got $orange", orange > 250)
        assertTrue("grey path/frontier window px > 800, got $grey", grey > 800)
        assertTrue("near-black background > 30% of px, got ${100.0 * bg / total}%", bg > 0.30 * total)
    }

    /**
     * Budget proxy: median raster frame time over 100 renders of a 3000-cube frame.
     * The number printed here is the sable raster proxy APPVIZ decision 9 asks for —
     * reported honestly even when it exceeds the 5 ms line (the phone GL path self-measures).
     */
    @Test fun perfMedianRaster3000Cubes() {
        val (view, bmp) = makeView(832, 750)
        val mid = frames[13]
        // force a full 3000-cube frame and a camera that actually sees them all
        view.feed.publish(mid)
        view.feed.publish(mid)
        view.cam.setFocus(doubleArrayOf(-50.0, -12.0, -16.0))
        view.cam.distM = 40.0
        view.cam.orbit(0.0, 0.0)
        val frame = view.sceneForTest()!!
        assertTrue("3000 cubes in the batch", frame.cubes.count >= 3000)
        val canvas = Canvas(bmp)
        // warm up Skia/JIT
        repeat(5) { view.renderFrameForTest(canvas) }
        val times = ArrayList<Long>(100)
        repeat(100) {
            val t0 = System.nanoTime()
            view.renderFrameForTest(canvas)
            times.add(System.nanoTime() - t0)
        }
        times.sort()
        val medMs = times[times.size / 2] / 1_000_000.0
        println("[world-perf] median raster render ${"%.2f".format(medMs)} ms over 100 renders @ ${frame.cubes.count} cubes (sable proxy)")
        assertTrue("render produced a frame", medMs > 0.0)
    }
}
