package com.ryan.dronerelay.world

/** Android PowerManager.THERMAL_STATUS_* mapped to an order this watchdog can compare (design decision 7). */
enum class ThermalLevel { OFF, SLIGHT, MODERATE, SEVERE }

/**
 * Pure render-budget watchdog (APPVIZ_DESIGN decision 7). The app wires real sources into
 * [note]; when [shouldTrip] says trip, the view turns itself OFF with a toast + Diag line.
 * Keep it side-effect free so the trigger rules are fully unit-testable.
 *
 * Trip rules (checked in this priority order):
 *  - median render frame time > [MEDIAN_TRIP_MS] ms over at least [MIN_SAMPLES] samples
 *  - thermal status >= MODERATE
 *  - battery < [BATTERY_TRIP_PCT] %
 *  - pilot loop slip signal > [PILOT_SLIP_TRIP_MS] ms
 */
class WorldBudget {

    private val feed = ArrayDeque<Double>(MAX_SAMPLES)
    private var batteryPct: Int? = null
    private var thermal: ThermalLevel = ThermalLevel.OFF
    private var slipMs: Long = 0L

    /** One rendered frame (+ optional freshest battery / thermal / pilot-slip readings). */
    @Synchronized
    fun note(feedMs: Double, batteryPct: Int? = null, thermalLevel: ThermalLevel? = null, pilotSlipMs: Long? = null) {
        feed.addLast(feedMs)
        while (feed.size > MAX_SAMPLES) feed.removeFirst()
        if (batteryPct != null) this.batteryPct = batteryPct
        if (thermalLevel != null) thermal = thermalLevel
        if (pilotSlipMs != null) slipMs = pilotSlipMs
    }

    /** Clear every sample and reading (call when the view toggles back on). */
    fun reset() {
        feed.clear()
        batteryPct = null
        thermal = ThermalLevel.OFF
        slipMs = 0L
    }

    /** Number of frame-time samples currently held. */
    fun sampleCount(): Int = feed.size

    /** Null when healthy; otherwise (false-positive-free) reason + human-readable short cause. */
    @Synchronized
    fun shouldTrip(): Pair<Boolean, String>? {
        if (feed.size >= MIN_SAMPLES) {
            val s = feed.sorted()
            val n = s.size
            val median = if (n % 2 == 1) s[n / 2] else (s[n / 2 - 1] + s[n / 2]) / 2.0
            if (median > MEDIAN_TRIP_MS) return Pair(true, "render budget ${"%.1f".format(median)}ms")
        }
        if (thermal.ordinal >= ThermalLevel.MODERATE.ordinal) return Pair(true, "thermal ${thermal.name.lowercase()}")
        batteryPct?.let { if (it < BATTERY_TRIP_PCT) return Pair(true, "battery $it%") }
        if (slipMs > PILOT_SLIP_TRIP_MS) return Pair(true, "pilot loop ${slipMs}ms")
        return null
    }

    companion object {
        const val MAX_SAMPLES = 60
        const val MIN_SAMPLES = 30
        const val MEDIAN_TRIP_MS = 5.0
        const val BATTERY_TRIP_PCT = 20
        const val PILOT_SLIP_TRIP_MS = 500L
    }
}
