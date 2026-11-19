package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * RYAN-ASTAR (ASTAR_GUIDE.md steps 1-4): 2-D A* on the coarse grid (PlanConfig.coarseCell =
 * 2x2 fine cells) over the horizontal (north, east) plane at the drone's current altitude
 * (down is held fixed; the goal-down only shapes the final point).
 *
 * Classification (precomputed per coarse cell, memoised for the whole search by stamp):
 *  - BLOCKED: some fine-cell centre within Euclidean routeMargin of the coarse centre
 *    queries OCCUPIED in the fine grid (inflate-by-radius+margin, checked at down);
 *  - FREE: all four fine cells of this coarse cell's 2x2 block query FREE;
 *  - UNKNOWN otherwise — fog: passable, but entering costs PlanConfig.unknownCostFactor x.
 *
 * Search: 8-connected moves (stepLen coarseCell or coarseCell*sqrt2), octile heuristic
 * (never scaled by unknownCostFactor — admissibility), f = g + h with smaller-h tie-break,
 * g updated on strict improvement only, closed set never re-expanded. The box is the
 * axis-aligned bbox of start/goal coarse cells padded by 8 m (dead-end escapes cross
 * UNKNOWN beyond the painted walls — the pad is what makes step 2 reachable); span clamped
 * to 220 m. Start and goal coarse cells are forced passable whatever the inflation says
 * (the deadEnd stub start cell is inflated-blocked and MUST expand).
 *
 * ROUTE INFLATION (FIX 1, t_bd5a3add smoke15 deadlock at --plan-contact-m 0.9): the blocked
 * radius is routeMargin = max(cfg.pathMargin, cfg.crashContactM). The commit gate on the
 * primitive side (PilotPlanner's CrashEnvelope at cfg.crashContactM) demands at least
 * crashContactM from OCC space; a route inflated by pathMargin ONLY threaded lanes whose
 * forward primitives the gate could never commit (0/108 committable at margins 0.9-1.1,
 * permanent stuck: A* threaded, the envelope vetoed, every cycle). Deriving the effective
 * inflation HERE (where cfg is read) keeps every route-planning margin in one place: with the
 * frozen default crashContactM = 0 routeMargin == pathMargin, so all contract behaviour and
 * the five RyanAstarStep* tests are byte-identical; the eval config's non-zero crashContactM
 * automatically inflates the search to the distance the gate will actually accept.
 *
 * PLAN-3Db step3 (cfg.cSpaceInflate, default ON): with the flag ON the blocked radius above is
 * floor-raised per OCCUPIED fine cell to max(routeMargin, r(d)) — r(d) the range-growing C-space
 * inflation measured from the drone pose (the search origin) to that cell's CENTRE (see
 * [CSpaceExpander]; window and per-cell gating in classify()). Whenever routeMargin >= the cap
 * (frozen defaults: 0.5 = cap; eval: 0.65 > cap) nothing changes; flag OFF reproduces the exact
 * pre-step3 search byte-identically, including every grid.query sequence.
 *
 * RyanAstar is reused across replans: all search state is per-instance primitive scratch
 * arrays sized to the largest box seen, revalidated by a generation stamp instead of being
 * re-zeroed, plus a custom binary heap over primitive arrays (step 4: 50 replans on the
 * 100 m field, mean <= 10 ms).
 */
class RyanAstar(private val cfg: PlanConfig = PlanConfig()) : RoutePlanner {
    private val coarse = cfg.coarseCell
    private val sqrt2 = sqrt(2.0).toFloat()

    // Search-box padding around the start/goal bbox, and the per-axis span clamp (m).
    private val padM = 8.0f
    private val maxSpanM = 220.0f

    // cellClass codes
    private val blocked = 0.toByte()
    private val free = 1.toByte()
    private val unknown = 2.toByte()

    // Fine-cell-centre query offsets (di,dj spanning the whole routeMargin radius) whose
    // Euclidean distance to the coarse centre is <= routeMargin; at the locked defaults
    // (margin 0.5, cell 0.25) the span is di,dj in -1..2 and the four corners fall outside
    // the margin (1.5*cell*sqrt2 > 0.5). "own" marks the +/-cell/2 offsets = this coarse
    // cell's own 2x2 fine block. The span scales with the margin so a crashContactM-sized
    // inflation (FIX 1) actually queries out to the radius it claims (the old hard-coded
    // -1..2 saw only 0.53 m — silently under-inflating any margin above that).
    private val qN: FloatArray
    private val qE: FloatArray
    private val qOwn: BooleanArray
    // PLAN-3Db step3: when cSpaceOn the q-array span is grown to max(routeMargin, cSpaceMarginCapM)
    // and each offset's squared distance qD2 to the coarse centre is precomputed; classify() then
    // admits ONLY offsets within the RANGE-GROWN radius max(routeMargin, r(d)) of the OCCUPIED fine
    // cell whose centre the offset points at (d measured from the drone pose = the query origin set
    // per search in route()). Flag OFF leaves the span at the old fixed margin => the q-arrays and
    // every grid.query sequence are EXACTLY the pre-step3 ones (byte-identical).
    private val cSpaceOn: Boolean = cfg.cSpaceInflate
    private val routeMargin: Float
    private val margin2: Float
    private val qD2: FloatArray
    private var cs: CSpaceExpander? = null

    // FIX 7b: THIN-blob smear ring (see ThinBlobClearance for the shared rule). Offsets strictly
    // BEYOND the FIX-1 margin whose Euclidean distance is <= thinMargin = margin + SMEAR + cell/2
    // (cell/2 pad so a centre-based hit covers every cell whose VOLUME reaches the gate radius —
    // conservative toward blocking, never under-inflating vs the commit gate). A coarse cell is
    // additionally BLOCKED when a thin-blob OCC cell's centre lies in this ring; thick-blob cells
    // in the ring are ignored, so real walls cost zero new inflation. Disabled (empty ring) when
    // cfg.thinBlobClearance is off, the envelope is off, or coarseCell is not a whole multiple of
    // cell — every frozen / frozen-off configuration keeps the pre-FIX search byte-identical.
    private val thinAware: Boolean
    private val perFine: Int
    private val tN: FloatArray
    private val tE: FloatArray
    private val tCellI: IntArray
    private val tCellJ: IntArray

    init {
        val f = cfg.cell
        val margin = max(cfg.pathMargin, cfg.crashContactM)
        routeMargin = margin
        margin2 = margin * margin + 1e-6f
        // PLAN-3Db step3: with the C-space flag ON the query span grows to the inflation cap
        // (max(routeMargin, cSpaceMarginCapM)) and each offset is admitted in classify() only if
        // the OCCUPIED fine cell it points at lies within the RANGE-GROWN radius of this coarse
        // cell. Flag OFF keeps the exact old span => byte-identical arrays and query sequences.
        val spanM = if (cSpaceOn) max(margin, cfg.cSpaceMarginCapM) else margin
        val m2 = spanM * spanM
        val lo = kotlin.math.ceil(0.5f - spanM / f).toInt()
        val hi = kotlin.math.floor(spanM / f + 0.5f).toInt()
        val ns = ArrayList<Float>()
        val es = ArrayList<Float>()
        val own = ArrayList<Boolean>()
        for (di in lo..hi) for (dj in lo..hi) {
            val dn = (di - 0.5f) * f
            val de = (dj - 0.5f) * f
            if (dn * dn + de * de <= m2 + 1e-6f) {
                ns.add(dn); es.add(de); own.add(abs(dn) == f / 2f && abs(de) == f / 2f)
            }
        }
        qN = FloatArray(ns.size) { ns[it] }
        qE = FloatArray(es.size) { es[it] }
        qOwn = BooleanArray(own.size) { own[it] }
        qD2 = FloatArray(ns.size) { ns[it] * ns[it] + es[it] * es[it] }

        val ratio = cfg.coarseCell / f
        val integralCoarse = ratio >= 1f && abs(ratio - ratio.toInt()) < 1e-6f
        thinAware = cfg.thinBlobClearance && cfg.crashContactM > 0f && integralCoarse
        perFine = if (integralCoarse) ratio.toInt() else 0
        val tn = ArrayList<Float>(); val te = ArrayList<Float>(); val ti = ArrayList<Int>(); val tj = ArrayList<Int>()
        if (thinAware) {
            val thinMargin = margin + ThinBlobClearance.SMEAR_MARGIN_M + f / 2f
            val t2 = thinMargin * thinMargin
            val tlo = kotlin.math.ceil(0.5f - thinMargin / f).toInt()
            val thi = kotlin.math.floor(thinMargin / f + 0.5f).toInt()
            for (di in tlo..thi) for (dj in tlo..thi) {
                val dn = (di - 0.5f) * f
                val de = (dj - 0.5f) * f
                val d2 = dn * dn + de * de
                // FIX 7b boundary stays the FIXED routeMargin² (thin arm untouched by step3;
                // `margin2` is margin² + the same 1e-6 eps the pre-step3 line used).
                if (d2 > margin2 && d2 <= t2 + 1e-6f) {
                    tn.add(dn); te.add(de)
                    // Fine-cell index containing (coarse centre + dn): centre = (ci*perFine +
                    // perFine/2)*f and dn = (di-0.5)*f  =>  fine index = ci*perFine + perFine/2 + di - 1.
                    // tCellI/tCellJ store the offset relative to ci*perFine (added in classify).
                    ti.add(perFine / 2 + di - 1)
                    tj.add(perFine / 2 + dj - 1)
                }
            }
        }
        tN = FloatArray(tn.size) { tn[it] }
        tE = FloatArray(te.size) { te[it] }
        tCellI = IntArray(ti.size) { ti[it] }
        tCellJ = IntArray(tj.size) { tj[it] }
    }

    // --- per-instance scratch, reused across replans (generation-stamped) ---
    private var cap = 0
    private var gScores = FloatArray(0)
    private var cameFrom = IntArray(0)
    private var searchStamp = IntArray(0)
    private var closedStamp = IntArray(0)
    private var classStamp = IntArray(0)
    private var cellClass = ByteArray(0)
    private var gen = 0

    // search box (per search): coarse index of the south-west corner + width in columns
    private var loN = 0
    private var loE = 0
    private var wCols = 1

    // --- custom binary heap on primitives; orders by f = g + h, ties broken by smaller h ---
    private var heapId = IntArray(4096)
    private var heapF = FloatArray(4096)
    private var heapH = FloatArray(4096)
    private var heapSize = 0

    // 8 directions: cardinal first (k < 4), then diagonal.
    private val dirN = intArrayOf(1, -1, 0, 0, 1, 1, -1, -1)
    private val dirE = intArrayOf(0, 0, 1, -1, 1, -1, 1, -1)

    override fun route(
        grid: GridView,
        from: RobotState,
        goalNorth: Float,
        goalEast: Float,
        goalDown: Float,
        nowMs: Long,
    ): List<RoutePoint> {
        val down = from.down
        // PLAN-3Db step3: the C-space query origin is the drone pose for THIS search (classify()
        // measures d from here to each OCCUPIED fine-cell centre). OFF => null, old path.
        cs = if (cSpaceOn) cfg.cSpaceExpander(from.north, from.east) else null
        val sN = floor(from.north / coarse).toInt()
        val sE = floor(from.east / coarse).toInt()
        val gN = floor(goalNorth / coarse).toInt()
        val gE = floor(goalEast / coarse).toInt()

        val startPt = RoutePoint(from.north, from.east, from.down)
        val goalPt = RoutePoint(goalNorth, goalEast, goalDown)
        if (sN == gN && sE == gE) return listOf(startPt, goalPt)

        // Box: bbox(start, goal) padded by padM each side, span clamped to maxSpanM.
        var loNi = min(sN, gN)
        var hiNi = max(sN, gN)
        var loEi = min(sE, gE)
        var hiEi = max(sE, gE)
        val maxCells = ceil((maxSpanM / coarse).toDouble()).toInt()
        var padN = ceil((padM / coarse).toDouble()).toInt()
        var padE = padN
        if (hiNi - loNi + 1 + 2L * padN > maxCells) padN = max(0, (maxCells - (hiNi - loNi + 1)) / 2)
        if (hiEi - loEi + 1 + 2L * padE > maxCells) padE = max(0, (maxCells - (hiEi - loEi + 1)) / 2)
        loNi -= padN; hiNi += padN
        loEi -= padE; hiEi += padE
        loN = loNi
        loE = loEi
        val rows = hiNi - loNi + 1
        wCols = hiEi - loEi + 1

        val size = rows.toLong() * wCols
        if (size > cap) {
            val s = size.toInt()
            cap = s
            gScores = FloatArray(s)
            cameFrom = IntArray(s)
            searchStamp = IntArray(s)
            closedStamp = IntArray(s)
            classStamp = IntArray(s)
            cellClass = ByteArray(s)
        }
        if (++gen == Int.MAX_VALUE) { // stamp exhaustion: stale entries can't alias anymore
            searchStamp.fill(0); closedStamp.fill(0); classStamp.fill(0); gen = 1
        }

        heapSize = 0
        val startId = id(sN, sE)
        val goalId = id(gN, gE)
        val h0 = heuristic(sN, sE, gN, gE)
        searchStamp[startId] = gen
        gScores[startId] = 0f
        cameFrom[startId] = -1
        heapPush(startId, h0, h0)

        val stepCard = coarse
        val stepDiag = coarse * sqrt2
        var found = false
        while (heapSize > 0) {
            val cur = heapPop()
            if (closedStamp[cur] == gen) continue
            closedStamp[cur] = gen
            if (cur == goalId) { found = true; break }
            val ci = loN + cur / wCols
            val cj = loE + cur - (cur / wCols) * wCols
            val g = gScores[cur]
            for (k in 0 until 8) {
                val ni = ci + dirN[k]
                val nj = cj + dirE[k]
                if (ni < loN || ni > hiNi || nj < loE || nj > hiEi) continue
                val nid = id(ni, nj)
                var cls = classify(grid, nid, ni, nj, down, nowMs)
                if (cls == blocked && nid != goalId) continue
                val step = if (k < 4) stepCard else stepDiag
                // Goal cell is forced passable and priced as FREE (may be inflation-blocked).
                val cost = if (cls == unknown && nid != goalId) step * cfg.unknownCostFactor else step
                val ng = g + cost
                if (searchStamp[nid] != gen) {
                    searchStamp[nid] = gen
                    gScores[nid] = ng
                    cameFrom[nid] = cur
                    val h = heuristic(ni, nj, gN, gE)
                    heapPush(nid, ng + h, h)
                } else if (ng < gScores[nid]) { // strict improvement only
                    gScores[nid] = ng
                    cameFrom[nid] = cur
                    val h = heuristic(ni, nj, gN, gE)
                    heapPush(nid, ng + h, h)
                }
            }
        }
        if (!found) return emptyList()

        // Reconstruct: exact start, coarse centres (skipped if equal to start), exact goal.
        val rev = ArrayList<Int>()
        var c = goalId
        while (c != startId) {
            rev.add(c)
            c = cameFrom[c]
        }
        val pts = ArrayList<RoutePoint>(rev.size + 2)
        pts.add(startPt)
        for (i in rev.indices.reversed()) {
            val cid = rev[i]
            val cn = (loN + cid / wCols + 0.5f) * coarse
            val ce = (loE + cid - (cid / wCols) * wCols + 0.5f) * coarse
            if (cn == from.north && ce == from.east) continue
            pts.add(RoutePoint(cn, ce, down))
        }
        pts.add(goalPt)
        return pts
    }

    private fun id(ci: Int, cj: Int): Int = (ci - loN) * wCols + (cj - loE)

    /** Octile heuristic in metres; admissible — NEVER multiplied by unknownCostFactor. */
    private fun heuristic(ci: Int, cj: Int, gi: Int, gj: Int): Float {
        val dx = abs(ci - gi)
        val dy = abs(cj - gj)
        return (dx + dy + (sqrt2 - 2f) * min(dx, dy)) * coarse
    }

    /** Three-state class of a coarse cell, memoised for this search (stamp = gen). */
    private fun classify(grid: GridView, cellId: Int, ci: Int, cj: Int, down: Float, nowMs: Long): Byte {
        if (classStamp[cellId] == gen) return cellClass[cellId]
        val cc = (ci + 0.5f) * coarse
        val ce = (cj + 0.5f) * coarse
        var allFree = true
        val csNow = cs
        for (q in qN.indices) {
            if (csNow != null && qD2[q] > margin2) {
                // PLAN-3Db step3 superset probe (flag ON, low-margin configs only — the default
                // span already equals the old one whenever routeMargin >= cap): this fine-cell
                // centre is BEYOND the old fixed routeMargin, so it may block the coarse cell only
                // if the RANGE-GROWN radius max(routeMargin, r(d)) reaches it. d = horizontal
                // distance from the drone (search origin) to the OCCUPIED fine-cell centre.
                val fn = cc + qN[q]; val fe = ce + qE[q]
                if (qD2[q] > csNow.effectiveSq(routeMargin, fn, fe)) continue
            }
            val st = grid.query(cc + qN[q], ce + qE[q], down, nowMs)
            if (st == CellState.OCCUPIED) {
                cellClass[cellId] = blocked
                classStamp[cellId] = gen
                return blocked
            }
            if (qOwn[q] && st != CellState.FREE) allFree = false
        }
        // FIX 7b: THIN-blob smear ring — a coarse cell is ALSO blocked when an OCCUPIED fine
        // cell further out (within routeMargin + SMEAR + cell/2) belongs to a THIN per-layer
        // blob (ThinBlobClearance.thinAt, per-cycle memoized). Thick-blob cells in the ring are
        // skipped: real walls cost no extra inflation (T3 no-paralysis guarantee). Conservative
        // toward FREE bookkeeping: ring hits never demote a FREE cell to UNKNOWN (only the
        // own-block 2x2 decides FREE, pre-FIX semantics).
        if (thinAware && tN.isNotEmpty()) {
            val kd = floor(down / cfg.cell).toInt()
            val fi0 = ci * perFine; val fj0 = cj * perFine
            for (q in tN.indices) {
                if (grid.query(cc + tN[q], ce + tE[q], down, nowMs) == CellState.OCCUPIED &&
                    ThinBlobClearance.thinAt(grid, fi0 + tCellI[q], fj0 + tCellJ[q], kd, nowMs, cfg.cell)) {
                    cellClass[cellId] = blocked
                    classStamp[cellId] = gen
                    return blocked
                }
            }
        }
        val cls = if (allFree) free else unknown
        cellClass[cellId] = cls
        classStamp[cellId] = gen
        return cls
    }

    // --- binary heap: min on f, ties broken toward smaller h (prefer known-free toward goal) ---
    private fun heapLess(a: Int, b: Int): Boolean =
        heapF[a] < heapF[b] || (heapF[a] == heapF[b] && heapH[a] < heapH[b])

    private fun heapSwap(a: Int, b: Int) {
        val ti = heapId[a]; heapId[a] = heapId[b]; heapId[b] = ti
        val tf = heapF[a]; heapF[a] = heapF[b]; heapF[b] = tf
        val th = heapH[a]; heapH[a] = heapH[b]; heapH[b] = th
    }

    private fun heapPush(id: Int, f: Float, h: Float) {
        if (heapSize == heapId.size) {
            val s = heapSize * 2
            heapId = heapId.copyOf(s)
            heapF = heapF.copyOf(s)
            heapH = heapH.copyOf(s)
        }
        var i = heapSize++
        heapId[i] = id; heapF[i] = f; heapH[i] = h
        while (i > 0) {
            val p = (i - 1) / 2
            if (!heapLess(i, p)) break
            heapSwap(i, p)
            i = p
        }
    }

    private fun heapPop(): Int {
        val top = heapId[0]
        heapSize--
        if (heapSize > 0) {
            heapId[0] = heapId[heapSize]
            heapF[0] = heapF[heapSize]
            heapH[0] = heapH[heapSize]
            var i = 0
            while (true) {
                val l = 2 * i + 1
                if (l >= heapSize) break
                val r = l + 1
                val m = if (r < heapSize && heapLess(r, l)) r else l
                if (!heapLess(m, i)) break
                heapSwap(m, i)
                i = m
            }
        }
        return top
    }
}
