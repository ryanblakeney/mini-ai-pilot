package com.ryan.dronerelay

/**
 * 0.13.18-field ONE-BUTTON autopilot for the REAL aircraft (Ryan in the field 2026-11-17).
 * Pure decisions only (JVM-tested); MainActivity does the Android side.
 * Flow: Ryan takes off by remote -> AUTOPILOT button (real aircraft linked + airborne + FC sim off) -> chooser
 * [Hover here] [Fly a saved route] [Cancel]. "Fly a saved route" lists the loaded map plan (if it has waypoints) and then every
 * saved plan (same store as the map's Save/Open) as "name (n wp)"; tapping one starts it at once: arm (silently when nothing
 * blocks it), take control, load the route, fly. Every blocker is shown on screen in plain words.
 */
object Autopilot {
    enum class Choice { HOVER, ROUTE }
    enum class Top { HOVER, PICK_ROUTE }
    enum class LeaveAction { CONTINUE, HOLD_KEEP_CONTROL }

    const val HOVER_LABEL = "Hover here"
    const val ROUTES_LABEL = "Fly a saved route"
    const val CANCEL_LABEL = "Cancel"
    const val NO_ROUTES = "No saved routes on this phone - draw one on the map and Save it"

    /** The big button shows whenever the REAL aircraft is linked and airborne (never on the FC-sim bench, never on the laptop sim). */
    fun buttonVisible(realLinked: Boolean, flying: Boolean, simOn: Boolean): Boolean = realLinked && flying && !simOn

    /** First chooser rows, in order. */
    fun topChoices(): List<String> = listOf(HOVER_LABEL, ROUTES_LABEL, CANCEL_LABEL)
    fun topAt(index: Int): Top? = when (topChoices().getOrNull(index)) { HOVER_LABEL -> Top.HOVER; ROUTES_LABEL -> Top.PICK_ROUTE; else -> null }

    data class RouteRow(val label: String, val plan: RoutePlan)

    /** Route list: the loaded map plan first (only if it has waypoints), then every saved plan with waypoints, as "name (n wp)". */
    fun routeRows(current: RoutePlan?, saved: List<RoutePlan>): List<RouteRow> {
        val rows = ArrayList<RouteRow>()
        if (current != null && current.waypoints.isNotEmpty()) rows += RouteRow("On the map: ${current.name.ifBlank { "Plan" }} (${current.waypoints.size} wp)", current)
        saved.filter { it.waypoints.isNotEmpty() }.forEach { rows += RouteRow("${it.name.ifBlank { "Plan" }} (${it.waypoints.size} wp)", it) }
        return rows
    }

    /**
     * The plan as the REAL aircraft flies it: RouteLimits clamp (heights 1-30 m), heights lifted to at least
     * [RealFlightGate.REAL_WP_MIN_H] so a route never trips the 2 m floor. Speeds: the active [FlightProfile] sets cruise.
     * Nothing is refused here (only a LANDING point or an empty plan is refused, by [startBlockers]).
     */
    fun realPlan(p: RoutePlan): RoutePlan = p.copy(waypoints = p.waypoints.map {
        val c = RouteLimits.clamp(it)
        c.copy(heightM = maxOf(c.heightM, RealFlightGate.REAL_WP_MIN_H))
    })

    fun checks(p: RoutePlan): List<WpCheck> = p.waypoints.map { WpCheck(it.lat, it.lon, it.heightM, it.type == WaypointType.LANDING) }

    /** Everything that blocks starting [choice] right now, in plain words (empty = go). Arm conditions only when not armed yet. */
    fun startBlockers(choice: Choice, gate: RealFlightGate, i: RealInputs, plan: RoutePlan?, pcLinkHasControl: Boolean): List<String> {
        val why = ArrayList<String>()
        if (pcLinkHasControl) why += "The PC link has control - stop it first"
        if (!gate.armed) why += gate.blockers(i)
        if (choice == Choice.ROUTE) {
            if (plan == null) why += "No route chosen"
            else why += RealFlightGate.routeProblems(checks(plan))
        }
        return why.distinct()
    }

    /**
     * Leaving the screen while the autopilot flies. The pilot loop is its own thread and FlightService (foreground service +
     * partial wake lock) keeps the process and that thread alive, with telemetry from the DJI SDK callback (not the Activity):
     * so with the service running the flight CONTINUES. Without it: hover in place and KEEP control (never a silent release
     * with no command stream).
     */
    fun onLeaveScreen(serviceKeepsLoopAlive: Boolean): LeaveAction = if (serviceKeepsLoopAlive) LeaveAction.CONTINUE else LeaveAction.HOLD_KEEP_CONTROL
}
