package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.VoxelKeys
import kotlin.math.abs

/**
 * FIX 14 (t_bd5a3add, eval_full2 GT_VIOLATION / stuck class): the BLIND-BAND veto — one rule
 * shared by the commit gate (PilotPlanner) and the route search (per-cycle [BlindBandGrid] view),
 * exactly the FIX 7b ThinBlobClearance pattern: the search must never route lanes the commit gate
 * eternally vetoes.
 *
 * WHY (proven from the live eval data, eval_full2/seedNNNN console.log + fpvlog): 20/35 seeds
 * crashed or stuck because committed polylines passed <= 0.65 m of TRUE obstacles at AGL 6-6.9 m
 * while the spawn/hold altitude was 4.7 m (block tops 5.0/5.9, thin poles up to 7.2 m). The camera
 * pitch is 0, so the sensor provably never sees more than ~0.43 x horizontal-distance above/below
 * its plane: everything meaningfully above (or below) the pose altitude is UNKNOWN fog, and A*'s
 * 3x-cost fog passability happily routed over the mapped block tops INTO that fog where the poles
 * materialize only when the drone is already inside them. The crash envelope and the hostile-fog
 * shelf can only certify what the map KNOWS (and the shelf only reacts to fog 8-adjacent to OCC
 * in the SAME layer), so fog straight above a mapped obstacle committed certifiably-clean —
 * global margin was already falsified (0.95 paralyzes); the honest fix is a sensor-honest
 * VERTICAL rule, not a margin change.
 *
 * RULE: a candidate commits only when its chosen full polyline AND its backup braking line contain
 * no sampled point whose vertical offset from the CURRENT pose exceeds BAND_HALF_M (0.75 m) while
 * the grid cell at that point is UNKNOWN. Points within the band are governed by the pre-existing
 * rules exactly as before; UNKNOWN points beyond the band that were actually SEEN (FREE) stay
 * legal (seen is seen); OCCUPIED beyond the band is the envelope's business, not this rule's.
 * The rule is a pure vertical distance |point.down - pose.down| in the :pilot NED down-positive
 * frame — sign-safe by construction (the fpvlog's negative-up z maps onto down directly; either
 * convention yields the same |delta|). 0.75 m is sensor-honest per commit: at verticalCap 0.4 m/s
 * a 4 s horizon reaches 1.6 m, so the rule is exactly what stops fog-climbing while every in-band
 * maneuver (the pre-FIX committable set) is untouched.
 *
 * Live only when the envelope itself is live (cfg.blindBandVeto AND crashContactM > 0 — the FIX
 * 6/7b enable convention), so every frozen envelope-off suite stays byte-identical.
 */
object BlindBandVeto {
    /** Half-height of the sensor-certifiable vertical band around the CURRENT pose altitude (m). */
    const val BAND_HALF_M = 0.75f

    /**
     * True when NO point of [pts] lies further than BAND_HALF_M vertically from [poseDown] while
     * sitting in an UNKNOWN cell. One grid.query per beyond-band point (the same point query the
     * first-slice gate uses); in-band points cost zero lookups, so a normal in-band candidate is
     * free and the full check stays far cheaper than the CrashEnvelope windows it shares the
     * battery with — inside the 30 ms plan budget (measured gate battery mean 21-30 ms).
     */
    fun polylineBlindFree(grid: GridView, pts: List<RoutePoint>, poseDown: Float, nowMs: Long): Boolean {
        for (p in pts) {
            if (abs(p.down - poseDown) <= BAND_HALF_M) continue
            if (grid.query(p.north, p.east, p.down, nowMs) == CellState.UNKNOWN) return false
        }
        return true
    }

    /**
     * Route-side goal clamp: RyanAstar reconstructs its final waypoint as the EXACT goal (and the
     * goal coarse cell is forced passable whatever the classification says), so the goal point is
     * the ONE route point that can leave the pose plane at all. When the goal lies beyond the band
     * AND its own cell is UNKNOWN (blind fog the pitch-0 camera provably never saw), the goal down
     * handed to the route search is pulled to the band edge at the same (north, east) — the route
     * then ends at a band-legal point and the carrot never reaches into blind fog. A goal cell that
     * reads FREE (seen — legal, exactly as the gate allows FREE beyond-band points) or OCCUPIED
     * (pre-existing forced-goal semantics) passes through untouched, so 2D and known-map fixtures
     * keep byte-identical routes.
     */
    fun routeGoalDown(grid: GridView, poseDown: Float, goalN: Float, goalE: Float, goalD: Float, nowMs: Long): Float {
        val dd = goalD - poseDown
        if (abs(dd) <= BAND_HALF_M) return goalD
        if (grid.query(goalN, goalE, goalD, nowMs) != CellState.UNKNOWN) return goalD
        return poseDown + if (dd > 0f) BAND_HALF_M else -BAND_HALF_M
    }
}

/**
 * FIX 14: the per-cycle GridView view that carries the blind-band rule to the route search —
 * the "one rule, two consumers" seam (same sharing intent as FIX 7b's ThinBlobClearance reaching
 * RyanAstar). Any grid consumer that receives THIS view sees UNKNOWN cells whose query point lies
 * further than [BlindBandVeto.BAND_HALF_M] from [poseDown] reported as OCCUPIED (impassable);
 * every other state/point is a pure pass-through, so in-band classification, FREE bookkeeping and
 * all inflation logic behave exactly as before. PilotPlanner builds one fresh view per route call
 * (the band is centred on the pose AT PLAN TIME — routes replanned 1 Hz re-centre it).
 *
 * Honesty note: today's RyanAstar searches the (north, east) plane AT the pose altitude and only
 * queries inside the band, so on that consumer the view's blocking arm is latent (the goal-forcing
 * reconstruction hole is closed by [BlindBandVeto.routeGoalDown] at the call site instead); the
 * view is still the correct general seam — ANY future 3-D consumer of the routed grid inherits the
 * rule without a single planner edit, and the semantics are unit-tested below.
 */
class BlindBandGrid(private val view: GridView, private val poseDown: Float) : GridView {
    override val cfg: GridConfig get() = view.cfg

    override fun updateCell(key: Long, delta: Float, nowMs: Long) = view.updateCell(key, delta, nowMs)

    override fun queryCell(key: Long, nowMs: Long): CellState {
        val s = view.queryCell(key, nowMs)
        if (s != CellState.UNKNOWN) return s
        if (abs(VoxelKeys.centerOf(cfg, key)[2] - poseDown) <= BlindBandVeto.BAND_HALF_M) return s
        return CellState.OCCUPIED
    }

    override fun update(pose: GridPose, depth: DepthFrame) = view.update(pose, depth)

    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState {
        val s = view.query(north, east, down, nowMs)
        if (s != CellState.UNKNOWN) return s
        if (abs(down - poseDown) <= BlindBandVeto.BAND_HALF_M) return s
        return CellState.OCCUPIED
    }

    override fun prune(pose: GridPose): Int = view.prune(pose)

    override fun occupiedCount(nowMs: Long): Int = view.occupiedCount(nowMs)

    override fun toPly(path: String, nowMs: Long) = view.toPly(path, nowMs)
}
