package com.ryan.dronerelay.world

import java.util.concurrent.atomic.AtomicReference

/**
 * One-slot snapshot bus between the control path and the world renderers
 * (APPVIZ_DESIGN decision 7, safety non-negotiable): [publish] is a plain AtomicReference
 * set — producers never wait, never throw, and no lock is ever shared with pilot/safety/
 * virtual-stick code. Readers ([latest]) get the newest snapshot or null.
 *
 * The pause/resume gate is a display gate only: while paused, incoming publishes are still
 * accepted into the slot but [latest] keeps returning the snapshot that was visible when
 * [pause] was called, so the view freezes on its last frame instead of blanking.
 */
class WorldFeed : WorldSnapshotProvider {

    private val slot = AtomicReference<WorldSnapshot?>()
    @Volatile private var gated = false
    @Volatile private var lastVisible: WorldSnapshot? = null

    /** Never blocks, never throws, never sends a command — a plain reference set. */
    fun publish(s: WorldSnapshot?) {
        slot.set(s)
        if (!gated) lastVisible = s
    }

    /** Newest visible snapshot (null when none published yet, or while paused with nothing shown). */
    fun latest(): WorldSnapshot? = if (gated) lastVisible else slot.get()

    /** Freeze the display on the last frame already handed out. */
    fun pause() {
        gated = true
        lastVisible = slot.get()
    }

    /** Unfreeze: the newest slot value becomes visible again from the next read. */
    fun resume() { gated = false }

    /** True while the pause gate holds the display on its last frame. */
    fun isPaused(): Boolean = gated

    override fun snapshot(): WorldSnapshot? = latest()
}

/**
 * Replays a list of snapshots (typically from [FpvlogReader]) into a [WorldFeed] at the
 * log's own `t` spacing, looping forever (APPVIZ_DESIGN decision 8). The caller drives the
 * clock: the app posts [step] from a Handler; tests inject a fake `nanoTime`. No threads,
 * no timers inside — [step] publishes every frame whose log time has come due since the
 * last call (a big clock jump can therefore publish several frames, last one wins the slot).
 */
class WorldReplayDriver(
    private val frames: List<WorldSnapshot>,
    private val feed: WorldFeed,
    private val nanoTime: () -> Long = System::nanoTime,
    private val rate: Double = 1.0
) {

    private var idx = 0
    private var tOriginNs = -1L
    private var lastDueMs = -1.0
    private val rateMs = if (rate > 0.0) rate else 1.0

    /** Frames handed to the feed so far (evidence for tests). */
    var published: Int = 0; private set

    /** Drive the clock: call with the wall clock progressing; publishes due frames into the feed. */
    fun step() {
        if (frames.isEmpty()) return
        if (tOriginNs < 0) {
            tOriginNs = nanoTime()
            lastDueMs = frames[0].tMs - 1.0
        }
        val elapsed = ((nanoTime() - tOriginNs) / 1_000_000.0) * rateMs
        // walk the log forward (across loop wraps the absolute timeline keeps growing)
        var guard = 0
        while (guard < frames.size) {
            val due = absDue(idx)
            if (elapsed < due || due <= lastDueMs) break
            lastDueMs = due
            feed.publish(frames[idx % frames.size])
            published++
            idx++
            guard++
        }
    }

    private fun absDue(i: Int): Double {
        val laps = i / frames.size
        val j = i % frames.size
        return laps * (frames.last().tMs + LOOP_GAP_MS) + frames[j].tMs
    }

    companion object {
        /** extra ms inserted when the replay wraps back to frame 0 */
        const val LOOP_GAP_MS = 250.0
    }
}
