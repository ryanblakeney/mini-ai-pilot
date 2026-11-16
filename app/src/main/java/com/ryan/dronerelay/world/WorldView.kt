package com.ryan.dronerelay.world

import android.content.Context
import android.graphics.Canvas
import android.os.Handler
import android.os.Looper
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.View
import android.widget.FrameLayout
import kotlin.math.abs

/**
 * World-view panel (APPVIZ_DESIGN decisions 3/6): owns the [OrbitCam] + [WorldScene] state,
 * subscribes to a [WorldFeed] by polling the latest snapshot once per render tick and only
 * rebuilding draw batches when the snapshot `seq` changes, and hosts either the GLES3
 * renderer (default, [WorldGlView]) or the Canvas raster renderer ([WorldRasterView],
 * `forceRaster` — used by Robolectric and as the emulator fallback).
 *
 * Gestures (on this panel only): drag = orbit yaw/pitch (pitch clamped to the chase band
 * -85..-5 deg the camera keeps), pinch = zoom 3..40 m, double-tap = chase-cam snapBehind
 * from the latest snapshot's body heading. Toggling this view never sends a command.
 */
class WorldView(context: Context, val forceRaster: Boolean = false) : FrameLayout(context) {

    val feed = WorldFeed()
    val cam = OrbitCam()
    val scene = WorldScene()

    private val raster: WorldRasterView? = if (forceRaster) WorldRasterView(context) else null
    private val gl: WorldGlView? = if (forceRaster) null else WorldGlView(context)
    private var current: SceneFrame? = null
    private var lastSeq = -1
    private var lastPose: Pose? = null

    private val handler = Handler(Looper.getMainLooper())
    private var attachedWindow = false
    private val tick = object : Runnable {
        override fun run() {
            poll()
            if (attachedWindow) handler.postDelayed(this, TICK_MS)
        }
    }

    private val gesture = GestureDetector(context, object : GestureDetector.SimpleOnGestureListener() {
        override fun onDown(e: MotionEvent) = true
        override fun onScroll(e1: MotionEvent?, e2: MotionEvent, dx: Float, dy: Float): Boolean {
            // drag: yaw follows the finger; pitch delta is capped per gesture and the
            // absolute camera elevation stays inside the chase band (see clampChasePitch)
            cam.orbit((-dx * YAW_DEG_PER_PX).toDouble(), (-dy * PITCH_DEG_PER_PX).toDouble())
            clampChasePitch()
            invalidate()
            return true
        }

        override fun onDoubleTap(e: MotionEvent): Boolean {
            val p = lastPose ?: return false
            cam.snapBehind(OrbitCam.yawDegFromQuatWxyz(p.quatWxyz))
            invalidate()
            return true
        }
    })

    private val pinch = android.view.ScaleGestureDetector(context,
        object : android.view.ScaleGestureDetector.SimpleOnScaleGestureListener() {
            override fun onScale(detector: android.view.ScaleGestureDetector): Boolean {
                cam.zoomBy((1.0 - detector.scaleFactor) * cam.distM)   // pinch out = zoom in
                invalidate()
                return true
            }
        })

    init {
        isClickable = true
        if (raster != null) {
            raster.cam = cam
            addView(raster, LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT))
        } else {
            gl!!.setSource(cam)
            addView(gl, LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT))
        }
    }

    private var bus: WorldFeed = feed

    /** Re-point this panel at a different bus (e.g. replay vs live grid). */
    fun setFeed(f: WorldFeed) { bus = f }

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        attachedWindow = true
        handler.postDelayed(tick, TICK_MS)
    }

    override fun onDetachedFromWindow() {
        attachedWindow = false
        handler.removeCallbacks(tick)
        super.onDetachedFromWindow()
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        val handled = pinch.onTouchEvent(event) || gesture.onTouchEvent(event)
        return handled || super.onTouchEvent(event)
    }

    /** Poll the feed once; rebuild draw batches only when the snapshot seq changed. */
    fun poll() {
        val s = bus.latest()
        if (s == null) {
            if (current != null) publish(null)
            return
        }
        lastPose = s.pose
        if (s.seq != lastSeq) {
            lastSeq = s.seq
            publish(scene.build(s))
            if (cam.follow) cam.focusOn(s.pose.pos)
        }
    }

    private var externalFeed: WorldFeed? = null

    private fun publish(f: SceneFrame?) {
        current = f
        raster?.frame = f
        gl?.frame = f
        if (raster != null) raster.invalidate()
    }

    /** ms of the most recent frame (scene build + raster draw, or GL self-measure). */
    fun currentFrameMs(): Double {
        val buildMs = scene.lastBuildNanos / 1_000_000.0
        return if (forceRaster) buildMs + (raster!!.lastRenderNanos / 1_000_000.0) else buildMs
    }

    // ---- app wiring hooks for the V3 world coordinator (display side only, never control) ----

    /** The GL view's self-measured [WorldBudget], or null on the raster path (the app samples [currentFrameMs] itself there). */
    fun glBudget(): WorldBudget? = gl?.budgetRef()

    /** Hand the watchdog's freshest battery/thermal/pilot-slip readings to the GL render thread (no-op on raster). */
    fun noteStatus(batteryPct: Int?, thermal: ThermalLevel?, slipMs: Long?) { gl?.noteStatus(batteryPct, thermal, slipMs) }

    /** Pause the GL render thread when the panel is torn down (no-op on raster); also
     * restarts the widening-only colour window so the next session seeds a fresh one. */
    fun pauseRender() { scene.resetColorWindow(); runCatching { gl?.onPause() } }

    // ---- deterministic test hooks (Robolectric drives the raster path through these) ----

    /** Draw batches for the latest fed snapshot (polls the feed first). */
    fun sceneForTest(): SceneFrame? {
        poll()
        return current
    }

    /** Force one deterministic raster frame onto [canvas] at the view's current size. */
    fun renderFrameForTest(canvas: Canvas) {
        poll()
        val v = raster ?: return
        v.renderScene(canvas)
    }

    private fun clampChasePitch() {
        // chase band: camera stays above the scene looking down 5..85 degrees — the same
        // 5..85 depression angles the task locks as the "-85..-5" view-pitch band (the sign
        // flips because OrbitCam stores camera elevation, not view depression).
        val p = cam.pitchDeg
        val clamped = p.coerceIn(5.0, 85.0)
        if (clamped != p) cam.orbit(0.0, clamped - p)
    }

    companion object {
        const val TICK_MS = 50L          // 20 fps cap (design decision 3)
        const val YAW_DEG_PER_PX = 0.35
        const val PITCH_DEG_PER_PX = 0.30
    }
}
