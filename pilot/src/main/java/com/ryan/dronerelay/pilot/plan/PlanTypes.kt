package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.VelCmd
import kotlin.math.max
import kotlin.math.sqrt

/**
 * PLAN-3Da shared types (PLAN3DA_DECISIONS_20261116 — these shapes are CONTRACTUAL:
 * guides, tests and follow-up workers compile against them; do not rename).
 * World frame is NED: x = north, y = east, z = DOWN positive, yaw clockwise from north
 * (same convention as pilot.map.GridPose / pilot.ports.RobotState).
 */

/** One world point on a planned route (metres, NED). */
data class RoutePoint(val north: Float, val east: Float, val down: Float)

/** Top-level behaviour state machine of the pilot (see PLAN-3Da decisions). */
enum class Behavior { CRUISE, LOOK, STUCK, ARRIVE }

/**
 * Every locked constant from PLAN3DA_DECISIONS_20261116 in one place, with the locked
 * defaults. Downstream code must read thresholds from here, never hard-code them.
 */
data class PlanConfig(
    // --- grid / geometry ---
    val cell: Float = 0.25f,                     // fine cell edge (GridConfig default)
    val droneRadius: Float = 0.30f,              // physical drone radius
    val inflationMargin: Float = 0.20f,          // planning slack on top of the radius
    val pathMargin: Float = 0.50f,               // inflate obstacles by droneRadius + inflationMargin
    val coarseCell: Float = 0.50f,               // A* search cell = 2x2 fine cells
    val unknownCostFactor: Float = 3.0f,         // UNKNOWN cells passable at ~3x cost
    // --- braking / latency ---
    val brakeAccel: Float = 2.0f,                // a in the braking rule, m/s^2
    val latencyS: Float = 0.4f,                  // L in the braking rule (total latency), s
    val speedRuleMargin: Float = 0.5f,           // v*L + v^2/(2a) <= freeDistance - margin
    val brakingCheckRadius: Float = 0.3f,        // drone-radius margin swept around the braking line
    /**
     * PLAN-3Db step 4 (t_2875e54f): SENSING-RANGE SPEED CAP (m/s) — the max speed that stops
     * inside the distance where a 5 cm pole is still >= 3 px wide for the eval camera
     * (d_see = fx·0.05/3), minus a 1.0 m sense buffer, inverted through the same braking model
     * RyanSafeCheck certifies with (see [senseSpeedCapMps]). Null (default) = gate OFF, every
     * frozen suite stays byte-identical. Non-null is MIN'd into the commit-gate speedCap AFTER
     * every grace branch in PilotPlanner, so it is an absolute ceiling regardless of which
     * grace branch was chosen. The eval runner sets it under --sense-speed and logs the
     * un-minned d_see_m / v_sense_mps values into results.json.
     */
    val senseSpeedCapMps: Float? = null,
    // --- planning horizons ---
    val carrotM: Float = 5.0f,                   // carrot distance along the route
    val commitSliceS: Float = 0.5f,              // known-free hard rule window
    val horizonS: Float = 4.0f,                  // primitive horizon
    val dtS: Float = 0.1f,                       // primitive sample dt
    val speedCap: Float = 1.5f,                  // horiz speed cap, m/s
    val lateralCap: Float = 0.4f,                // right/left cap, m/s
    val verticalCap: Float = 0.4f,               // up/down cap, m/s
    val horizAccelCap: Float = 1.5f,             // constant-accel ramp cap, horiz m/s^2
    val vertAccelCap: Float = 1.0f,              // constant-accel ramp cap, vert m/s^2
    val fwdSpeeds: List<Float> = listOf(0f, 0.4f, 0.8f, 1.2f, 1.5f),
    val rightSpeeds: List<Float> = listOf(-0.4f, 0f, 0.4f),
    val downRates: List<Float> = listOf(-0.4f, 0f, 0.4f),
    val yawRates: List<Float> = listOf(-15f, 0f, 15f),   // deg/s
    // --- yaw bins ---
    val yawBins: Int = 24,                       // 24 bins of 15 deg, round-to-nearest
    val yawBinDeg: Float = 15.0f,
    // --- crash-contact envelope (round 6; ADDITIVE, default 0 = gate OFF so frozen tests
    //     keep byte-identical behaviour; the PLAN-3D eval runner sets 0.65 = twin DRONE_CONTACT_M) ---
    val crashContactM: Float = 0f,             // committed primitive polylines AND their backup braking lines must keep this much clearance from OCCUPIED cell volumes (CrashEnvelope)
    /**
     * PLAN-3Db step3 (t_2875e54f): range-growing C-space inflation (DROAN-style C-space expansion)
     * over the COARSE occupied cells only (the fine 0.10 m grid is untouched — its crash-arm veto
     * already covers the near-field exact volume; the thin-obstacle arm ThinBlobClearance is
     * untouched — that is the thin arm, a different smear rule). The 0.25 m grid quantizes box
     * corners/edges optimistically: the residual eval crashes are box_contact grazes at a claimed
     * ~0.6 m clearance, and sensing uncertainty GROWS WITH RANGE, so the inflation radius grows
     * with the horizontal distance d from the drone (the query origin) to the occupied cell
     * CENTRE:  r(d) = min(cap, droneRadius + marginBase + slope*d). Applied at query/expansion
     * time only (per-cell inside the CrashEnvelope window and the A* classification — never a
     * full-map dilation pass). It never SHRINKS an existing fixed margin: a cell's blocking radius
     * is max(callerBase, r(d)) — crashContactM and FIX-1's routeMargin stay floors, so inflation
     * only ever adds. See [CSpaceExpander]. Default ON; live only where the caller activates it
     * (PilotPlanner passes an expander only while the crash envelope is live, crashContactM > 0),
     * so every frozen envelope-off suite keeps the exact old fixed-margin code path.
     */
    val cSpaceInflate: Boolean = true,
    val cSpaceDroneRadiusM: Float = 0.15f,     // C-space drone radius (the inflated body ball)
    val cSpaceMarginBaseM: Float = 0.10f,      // planning slack at zero range
    val cSpaceMarginSlope: Float = 0.05f,      // extra slack per metre of horizontal range
    val cSpaceMarginCapM: Float = 0.50f,       // inflation cap — bounded, never a wall of fog
    /**
     * FIX 6 (t_bd5a3add, smoke19 seed 5000): map-blob support for the crash envelope. When true
     * AND crashContactM > 0, a committed polyline (and its braking line) additionally keeps
     * crashContactM from the SOLID OCC blobs — per-layer 8-connected occupied regions closed
     * against quantization pockets (BlobEnvelope). This closes the smoke19 class: a thin true
     * pole mis-mapped as a smeared blob 0.5-0.9 m off truth, whose slot the per-cell envelope
     * could not reject (leaked at true clearance 0.013-0.384 m while honoring 0.65 per-cell).
     * Default ON; only live when the envelope itself is live (crashContactM > 0), so every
     * frozen byte-identical suite (envelope off) is untouched.
     */
    val envelopeBlobSupport: Boolean = true,
    /**
     * FIX 7b (t_bd5a3add, smoke19/20/21 seed 5000): thin-map-blob smear-aware clearance. When true
     * AND crashContactM > 0, a committed polyline (and its braking line) additionally keeps
     * crashContactM + 0.45 m (ThinBlobClearance.requiredM) from the EUCLIDEAN surface of any THIN
     * OCC blob (per-layer 8-connected region with max inscribed thickness <= 3 cells: smear
     * columns, thin wall stubs) — the grid demonstrably displaces thin structures by up to ~0.5 m,
     * so 0.65 per-cell around a smeared blob does NOT guarantee 0.65 from the true obstacle
     * (smoke19/20: gt_min ~0.02 with every per-cell/blob test satisfied). Thick clusters (>= 4
     * cells) keep exactly the previous behavior (0.65 + the unchanged FIX 6 closing). RyanAstar
     * inflates thin blobs by the same radius (one rule, two consumers) so routes never thread lanes
     * the commit gate eternally vetoes (smoke19/21 crawl-paralysis class). Default ON; live only
     * when the envelope itself is live, so frozen envelope-off suites stay byte-identical.
     */
    val thinBlobClearance: Boolean = true,
    /**
     * FIX 17 (t_bd5a3add, eval_full5 seeds 5020/5030 permanent thin-arm stall): pose-inside-thin-
     * envelope NON-APPROACH escape. Evidence (Plan3dStallSubArmProbeTest @ 276a708): at the 5020/
     * 5030 stall poses the pose-to-thin-blob clearance is 0.949 / 0.893 m, BELOW
     * ThinBlobClearance.requiredM(0.65) = 1.10 m, so EVERY candidate violates the thin arm at
     * worldPoints[0] (every polyline starts at the pose) — total wipeout, permanent honest stall:
     * escape from the trap is impossible because the frozen rule rejects every candidate at the
     * first sample. When true AND crashContactM > 0 AND thinBlobClearance, and the CURRENT pose is
     * inside the thin smear envelope (i.e. ThinBlobClearance.pointClear(pose) is false), the thin
     * arm for BOTH the chosen polyline AND the backup braking line relaxes to STRICT NON-APPROACH:
     * a sample passes if its squared thin distance is >= the pose's squared thin distance minus
     * 1e-3 (never closer to thin space than the pose already is; the pose sample itself trivially
     * passes) OR its normal thin check passes. Outside escape mode the arm is EXACTLY the
     * pre-existing pointClear per sample (byte-identical). The raw CrashEnvelope stays HARD (probe:
     * the 21 raw first-vetoes at 5030 remain and are fine — the top scorer just comes from the
     * survivors), BlobEnvelope/fog/band/backup untouched, RyanAstar untouched (one thin rule, its
     * semantics unchanged — the escape is a PilotPlanner commit-gate policy). Default ON; live only
     * when the envelope itself is live, so frozen envelope-off suites stay byte-identical; escape-
     * OFF reproduces the pre-FIX-17 behavior byte-identically (it is what the probe measures).
     */
    val thinPoseEscape: Boolean = true,
    /**
     * FIX 11a (t_bd5a3add smoke23 spawn-in-fog freeze): relax ONLY the first-slice KNOWN
     * requirement for the commit gate when the pose is certifiably clear — a first-slice cell
     * passes if it is NOT OCCUPIED AND (known-FREE OR within FIRST_SLICE_POSE_GRACE = 0.5 m of
     * the CURRENT pose). The cells you are standing on may be UNKNOWN fog; everything beyond
     * must be known-free exactly as before. RATIONALE: MAP-1 cannot retrodict cells inside
     * minRay/pose shadow — the drone's own occupied cells are UNKNOWN at spawn — so without
     * grace the frozen PLAN-3Da hard rule starves a spawn-in-fog planner forever (proven by
     * Plan3dSpawnReplayProbeTest: ~83/135 first-slice rejections on ~every tick; 24,798 free
     * rejections across the 300-tick smoke23_s5000 replay with thin OFF / 21,117 with thin ON,
     * only 11-17/300 ticks committable). Default ON; OFF = byte-identical frozen behavior.
     * NEVER applied in RyanSafeCheck/backup — UNKNOWN stays unsafe there (backup must stay
     * conservative); commit-gate first slice ONLY.
     */
    val firstSlicePoseGrace: Boolean = true,
    /**
     * FIX 12 (t_bd5a3add smoke23 spawn-in-fog freeze, BACKUP corridor arm): pose-adjacent fog
     * grace for the BACKUP gate. At spawn the ring of cells within ~0.5 m of the pose is
     * permanently UNKNOWN (camera sits 0.30 m ahead of the pose origin + min-ray shadow — MAP-1
     * can never paint cells closer than ~0.5 m), so RyanSafeCheck's braking line (starting only
     * 0.18-0.75 m from the pose) always crosses that ring: backupSafe=false for ~114/135
     * candidates EVERY tick, maxSafeSpeed's ray-walk dies on its first step (UNKNOWN -> free=0
     * -> v_cap=0), LOOK sweeps forever, drone frozen at spawn in 17/23 eval seeds. When true:
     *  - backupSafe passes if its graced re-evaluation holds: every "offending" braking-line
     *    sample (no known-FREE cell centre within brakingCheckRadius, same arithmetic as
     *    RyanSafeCheck/PlanTestSupport) is UNKNOWN-only AND within POSE_BACKUP_GRACE = 0.5 m of
     *    the CURRENT pose. An OCCUPIED centre behind any offending sample stays fatal.
     *  - the speed gate uses the same ray-walk (cell/4 steps, 20 m cap, same v-rule inverse)
     *    but UNKNOWN samples within 0.5 m of the pose are skipped (the walk continues); the
     *    first non-FREE beyond the ring sets the free distance; OCCUPIED anywhere = v 0.
     * OFF reproduces the frozen behavior byte-identically (RyanSafeCheck untouched, UNKNOWN
     * strictly unsafe on the braking corridor). RyanSafeCheck.kt and the BackupChecker
     * interface are FROZEN — the grace lives in a PilotPlanner-local wrapper.
     */
    val backupPoseGrace: Boolean = true,
    /**
     * FIX 15 (t_bd5a3add class B1, smoke27/seed5022 mid-route backup-braking starvation): the
     * FIX 12 grace is ring-majority-ELIGIBLE only (poseRingIsBlindFog), but live froze at ~2.5 m
     * off spawn whose pose ring was half-painted (console disk=FFFUUFUUU = 3/8 UNKNOWN at the
     * ring probe): grace OFF there, and EVERY candidate's braking line crossed the in-band
     * UNKNOWN edge just beyond the painted area (rejBackup 24-27/tick of ~40 survivors for 11 s,
     * gt_min >= 1.6 m the whole time — nothing was actually near the drone). When true the backup
     * grace applies at ANY pose as a PER-SAMPLE rule: a candidate whose braking line fails plain
     * backupSafe ONLY on UNKNOWN offenders lying within BACKUP_OFFENDER_GRACE_M = 0.6 m of the
     * CURRENT pose passes the graced arm (the ring MAP-1 structurally cannot paint is
     * camera-mount-bound ~0.5 m and the braking line always starts inside it); OCCUPIED offenders
     * stay fatal, UNKNOWN beyond 0.6 m stays fatal (the corridor-escape crash class keeps its
     * lookable-fog rejection — its offender sits beyond the cap), and the arm only ever RELAXES
     * (a fully-clean recomputation is not eligible; an injected checker's false without
     * UNKNOWN-only in-cap offenders behind it stays false). The speed gate gets the same walk
     * with the 0.6 m skip, consumed as a floor RAISE max(baseCap, gracedCap). OFF keeps the
     * byte-identical FIX 12 ring-eligibility path. Evidence: smoke27 seed5022 offender histogram
     * — 102 of 126 motion candidates UNKNOWN-only-salvageable, max offender sample distance
     * <= 0.60 m (66 of them already <= 0.5 m = the FIX 12 gap of 36 candidates the ring rule
     * could never reach); see Plan3dSmoke27BackupStarveTest.
     *
     * DEFAULT FALSE by construction: the frozen wall (Plan3dFix11GraceAndFloorTest
     * .graceDoesNotLeakIntoBackup, Plan3dFix12BackupGraceTest.graceOffSameGridStillStarves,
     * Plan3dRouteCorridorEscapeTest) all build plain PlanConfig() instances and pin the
     * frozen UNKNOWN-is-unsafe backup semantics — an ON default would silently relax those
     * pins. The eval/runner wiring (plan3dPlanConfig, Plan3dSanity) opts IN, which is where
     * the live smoke27 class B1 starvation occurs.
     */
    val backupPerSampleGrace: Boolean = false,
    /**
     * FIX 14 (t_bd5a3add, eval_full2 GT_VIOLATION / stuck class): the blind-band veto. When true
     * AND crashContactM > 0, a committed candidate's FULL polyline AND its backup braking line may
     * contain no sampled point further than BlindBandVeto.BAND_HALF_M (0.75 m) vertically from the
     * CURRENT pose whose cell is UNKNOWN. The pitch-0 camera provably sees at most ~0.43 x
     * horizontal distance above/below its plane, so beyond-band UNKNOWN is blind fog that may hide
     * exactly the thin poles (12 cm poles spanning up to 7.2 m while the hold altitude is 4.7 m)
     * that caused the eval_full2 crashes — A*'s 3x-cost fog routing walked over the mapped block
     * tops into it (committed true clearances down to -0.028 m at AGL 6-6.9). Points within the
     * band and beyond-band points the sensor actually SAW (FREE) are legal; OCCUPIED beyond the
     * band belongs to the crash envelope. The route search carries the same rule through a
     * per-cycle BlindBandGrid view + the blind-fog goal clamp (one rule, two consumers — the FIX
     * 7b pattern), so A* never routes lanes the gate eternally vetoes. Default ON; live only when
     * the envelope itself is live, so frozen envelope-off suites stay byte-identical.
     */
    val blindBandVeto: Boolean = true,
    /**
     * FIX 11b (t_bd5a3add smoke23 D1 closure): twin-actuation speed floor (m/s). The Blocks twin
     * attenuates/deadzones sub-0.35 m/s commands, and the constant-accel primitive ramp commits
     * the v=0.4 primitives at only ~0.33 m/s slice-average — slow commits physically never
     * actuate (twin barely moves). When > 0, a committed motion candidate's slice velocity is
     * raised ALONG its own direction to at least this floor BEFORE the gates, so envelope/fog/
     * backup/speed certify the velocity actually commanded and backup keeps stop semantics for
     * it; zero-motion commands are never floored. Default 0 = OFF: :pilot frozen fixtures stay
     * byte-identical (with the floor active they no longer are — faster actuation changes walk
     * geometry around UNMAPPED true obstacles, which no map-level gate can certify). The runner
     * plan3dPlanConfig sets 0.4 = the twin-actuation floor for every twin/eval/replay path.
     */
    val commitSpeedFloorMps: Float = 0f,
    // --- behaviour timeouts / gates ---
    val lookTimeoutS: Float = 3.0f,              // LOOK after 3 s stalled
    val stuckTimeoutS: Float = 3.0f,             // STUCK after 3 s with no valid candidate
    val lookYawRateDps: Float = 15.0f,           // in-place yaw-scan rate during LOOK, deg/s (runner may raise so a full 360 deg sweep fits one LOOK window)
    val arriveGateM: Float = 1.0f,               // ARRIVE gate (RouteLimits.REACH_M)
    // --- scoring weights ---
    val wProgress: Float = 1.0f,
    val wClearance: Float = 0.3f,
    val wLookWhereYouFly: Float = 0.5f,
    val wSmoothness: Float = 0.2f,
    val wInformation: Float = 0.0f,
    val wVisibility: Float = 0.0f,
    // --- logging / limits ---
    val maxCandidates: Int = 8,                  // fpvlog 'c' list cap
    val maxPathPoints: Int = 32                  // fpvlog polyline cap
)

/**
 * PLAN-3Db step3 (t_2875e54f): the range-growing C-space expander (DROAN-style expansion of the
 * COARSE occupied cells), constructed per plan cycle at the QUERY ORIGIN (the drone's current
 * pose) from the PlanConfig knobs. r(d) = min(cap, droneRadius + marginBase + slope*d) where d is
 * the HORIZONTAL distance from the origin to the occupied cell CENTRE; the blocking radius of a
 * cell against a caller with fixed base margin is max(base, r(d)) — an expansion floor under the
 * caller's own rule, never a shrink. Null expander (flag off / envelope off) = the exact old
 * fixed-margin code paths, byte-identical.
 */
class CSpaceExpander(
    val originN: Float,
    val originE: Float,
    private val droneRadiusM: Float,
    private val marginBaseM: Float,
    private val marginSlope: Float,
    val capM: Float,
) {
    /** Supremum of r(d) over all d — window-size bound for the scan (sized, then tested per cell). */
    val maxRadius: Float = max(droneRadiusM + marginBaseM, capM)

    /** r(d) for the cell whose centre is (cellN, cellE). One sqrt, O(1). */
    fun radiusAt(cellN: Float, cellE: Float): Float {
        val dn = cellN - originN; val de = cellE - originE
        val r = droneRadiusM + marginBaseM + marginSlope * sqrt(dn * dn + de * de)
        return if (r < capM) r else capM
    }

    /** max(base, r(cellCentre)) squared + the inclusive-boundary eps convention (CrashEnvelope). */
    fun effectiveSq(base: Float, cellN: Float, cellE: Float): Float {
        val r = max(base, radiusAt(cellN, cellE))
        return if (r <= 0f) 0f else r * r + 1e-5f
    }
}

/** Null when cSpaceInflate is off — callers then take the byte-identical fixed-margin path. */
fun PlanConfig.cSpaceExpander(originN: Float, originE: Float): CSpaceExpander? =
    if (!cSpaceInflate) null
    else CSpaceExpander(originN, originE, cSpaceDroneRadiusM, cSpaceMarginBaseM, cSpaceMarginSlope, cSpaceMarginCapM)

/** One planning cycle result (PlanOutput maps onto the frozen fpvlog `paths` record). */
data class PlanOutput(
    val cmd: VelCmd,
    val behavior: Behavior,
    val chosen: List<RoutePoint>?,           // planned path world points (<= 32 for fpvlog)
    val backup: List<RoutePoint>?,           // backup stop path or null
    val candidates: List<List<RoutePoint>>,  // up to 8 top candidates for logging
    val tag: String?,
)
