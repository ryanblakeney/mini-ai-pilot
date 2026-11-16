package com.ryan.dronerelay

import android.content.Context
import android.content.SharedPreferences
import android.os.Handler
import android.os.Looper
import android.widget.Toast
import com.ryan.dronerelay.world.ThermalLevel
import com.ryan.dronerelay.world.WorldBudget
import com.ryan.dronerelay.world.WorldFeed
import com.ryan.dronerelay.world.WorldReplayDriver
import com.ryan.dronerelay.world.WorldSnapshot
import com.ryan.dronerelay.world.WorldView
import java.io.InputStreamReader

/**
 * V3 glue between the Fly HUD's `World` tile and the world renderers (APPVIZ_DESIGN decisions 6-8).
 * Display side ONLY — safety invariant, decision 7: this class holds no FlightLink, never imports
 * Pilot/FlightLink and cannot send a command; every path out of here ends at [WorldFeed.publish]
 * (a plain AtomicReference set) or a View. Proven by world/WorldToggleSafetyTest.
 *
 * Lifecycle: [toggle] ON -> build a [WorldView] (GL on device, raster when [forceRaster]), attach it
 * to the HUD panel, start the replay driver when no live grid feeds the bus (today: never), and run
 * the watchdog every ~1 s: battery % / thermal status / pilot-loop staleness are re-read from the
 * SAME sources the 0.13.0 HUD alerts use (injected so this class owns no listeners), noted into the
 * active [WorldBudget]; a trip turns the panel OFF with a toast + `[world] auto-off: reason` log line.
 *
 * Staleness signal (documented choice): telemetry age = ms since the last telemetry frame arrived
 * (MainActivity's lastTeleWallMs — the same source that drives the LINK LOST alert and the [perf]
 * lines). It is the most honest pilot-loop slip proxy the app already measures: every pilot command
 * and the safety layer's own "command stale" rule key off telemetry arrival, so when that feed goes
 * quiet the control loop is effectively stalled. Null (never trips) while no link is connected, so
 * replay-on-the-bench never auto-offs on staleness.
 */
class WorldCoordinator(
    private val ctx: Context,
    private val hud: FlyHud,
    private val prefs: SharedPreferences,
    /** Freshest phone battery % (null unknown) — the 0.13.0 HUD alert source. */
    private val batteryPct: () -> Int? = { null },
    /** Raw PowerManager.THERMAL_STATUS_* int — the 0.13.0 thermal listener's value (registered ONCE by MainActivity). */
    private val thermalStatus: () -> Int = { 0 },
    /** Pilot-loop staleness in ms (telemetry age), null when no link — see class doc. */
    private val pilotSlipMs: () -> Long? = { null },
    private val onLog: (String) -> Unit = {},
    private val toast: (String) -> Unit = { Toast.makeText(ctx, it, Toast.LENGTH_SHORT).show() },
    private val mainHandler: Handler = Handler(Looper.getMainLooper()),
    private val nanoTime: () -> Long = System::nanoTime
) {
    /** The live panel while ON, null while OFF. Public read for tests/render hooks. */
    var worldView: WorldView? = null; private set

    /** Replay frames once loaded (process-wide cache: the fixture is a few-MB asset). */
    var frames: List<WorldSnapshot>? = null; private set

    /** The bus every panel session reads (publish target for the future live grid; tests assert on it). */
    val feed = WorldFeed()
    private var driver: WorldReplayDriver? = null
    private val budget = WorldBudget()

    private val replayStep = object : Runnable {
        override fun run() { driver?.step(); mainHandler.postDelayed(this, REPLAY_STEP_MS) }
    }
    private val watchdog = object : Runnable {
        override fun run() {
            if (tickWatchdog() == null && hud.worldOn) mainHandler.postDelayed(this, WATCHDOG_MS)
        }
    }

    /** HUD tile pressed (or anything else flips the view). */
    fun toggle() { if (hud.worldOn) off() else on() }

    fun on() {
        if (hud.worldOn) return
        budget.reset()
        feed.resume()
        val v = WorldView(ctx, forceRaster = forceRaster)
        v.setFeed(feed)
        worldView = v
        hud.setWorldOn(true)
        hud.attachWorldPanel(v)
        if (replayEnabled()) startReplay()
        mainHandler.removeCallbacks(watchdog); mainHandler.postDelayed(watchdog, WATCHDOG_MS)
        Diag.d("world", "[world] view ON source=${if (replayEnabled()) "replay" else "none (no live grid)"}")
        onLog("[world] view on")
    }

    /** Tear down: stop every handler, freeze + pause the renderers, reset the budget. reason != null = auto-off. */
    fun off(reason: String? = null) {
        mainHandler.removeCallbacks(replayStep)
        mainHandler.removeCallbacks(watchdog)
        worldView?.let { feed.pause(); it.pauseRender() }   // GL render thread must stop on OFF
        hud.attachWorldPanel(null)
        hud.setWorldOn(false)
        worldView = null
        driver = null
        budget.reset()
        if (reason != null) {
            Diag.d("world", "[world] auto-off: $reason")
            onLog("[world] auto-off: $reason")
            toast("World view off: $reason")
        }
    }

    /** "World source: replay (bench)" switch changed in Settings: re-decide what feeds the bus. */
    fun sourceChanged() {
        if (!hud.worldOn) return
        mainHandler.removeCallbacks(replayStep)
        driver = null
        if (replayEnabled()) startReplay() else Diag.d("world", "[world] replay off, no live grid yet - panel shows no frames")
    }

    /** Activity onDestroy hygiene: everything off, no callbacks left queued. */
    fun shutdown() {
        mainHandler.removeCallbacks(replayStep); mainHandler.removeCallbacks(watchdog)
        off()
    }

    /** True while nothing else feeds the bus (live grid is a future MAP-1 drop-in) -> replay drives the panel. */
    private fun liveGridPresent(): Boolean = false

    private fun replayEnabled(): Boolean = !liveGridPresent() && prefs.getBoolean(PREF_REPLAY, true)

    private fun startReplay() {
        val fs = frames ?: loadFrames().also { frames = it }
        if (fs.isEmpty()) { Diag.d("world", "[world] replay: no frames loaded"); return }
        driver = WorldReplayDriver(fs, feed, nanoTime)
        mainHandler.removeCallbacks(replayStep)
        mainHandler.postDelayed(replayStep, REPLAY_STEP_MS)
    }

    /** One watchdog pass (~1 s cadence): sample the sources, note the budget, trip -> OFF + toast + log. */
    fun tickWatchdog(): String? {
        val v = worldView ?: return null
        val batt = batteryPct()
        val thermal = thermalLevelOf(thermalStatus())
        val slip = pilotSlipMs()
        v.noteStatus(batt, thermal, slip)                       // GL path: the render thread self-times and folds these in
        val b = v.glBudget() ?: budget                          // decision 7: GL self-measures; raster samples here
        if (v.glBudget() == null) b.note(v.currentFrameMs(), batt, thermal, slip)
        val trip = b.shouldTrip() ?: return null
        off(trip.second)
        return trip.second
    }

    /** Test/bench hook: step the replay driver now (the Handler cadence is the app-side driving). */
    fun stepReplayForTest() { driver?.step() }

    private fun loadFrames(): List<WorldSnapshot> = try {
        val out = ArrayList<WorldSnapshot>()
        InputStreamReader(ctx.assets.open(ASSET), Charsets.UTF_8).use { r ->
            com.ryan.dronerelay.world.FpvlogReader.read(r) { out.add(it) }
        }
        Diag.d("world", "[world] replay fixture: ${out.size} frames")
        out
    } catch (e: Throwable) {
        Diag.d("world", "[world] replay fixture failed: ${e.message}")
        emptyList()
    }

    companion object {
        const val PREF_REPLAY = "worldReplay"        // Settings checkbox, default ON while nothing else feeds the feed
        const val ASSET = "world_replay_sample.fpvlog.jsonl"
        const val WATCHDOG_MS = 1000L
        const val REPLAY_STEP_MS = 50L

        /** Public test/bench hook: deterministic raster path everywhere (Robolectric sets this true). */
        @Volatile @JvmStatic var forceRaster: Boolean = false

        /** PowerManager.THERMAL_STATUS_* -> the order WorldBudget compares (0 none, 1 light, 2 moderate, 3+ severe/critical...). */
        fun thermalLevelOf(androidStatus: Int): ThermalLevel = when {
            androidStatus >= 3 -> ThermalLevel.SEVERE
            androidStatus == 2 -> ThermalLevel.MODERATE
            androidStatus == 1 -> ThermalLevel.SLIGHT
            else -> ThermalLevel.OFF
        }
    }
}
