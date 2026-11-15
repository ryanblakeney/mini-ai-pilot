package com.ryan.dronerelay

/**
 * WHO the followed person is, and the only code allowed to say "that is them again" (Claude Code 2026-11-13, after the bench
 * test where the single-fingerprint check re-locked onto four different people in 13 seconds). Pure Kotlin, JVM-tested.
 *
 *  - GALLERY: up to [maxGallery] looks of the target collected while it is tracked (front, side, back, light changes).
 *    Entry 0 is the anchor from the moment of selection and is never evicted. A look is added only if it still resembles
 *    the gallery (>= ReID.addMinFor) so a tracker identity swap cannot poison it.
 *  - NEGATIVES: looks of other people seen IN THE SAME FRAME as the target. Someone visible next to the target is
 *    provably not the target, so a candidate must beat its resemblance to every known bystander.
 *  - DECISION ([pick]): best candidate must score >= matchMin against the gallery, beat the next-best person in view by
 *    [margin], beat the negatives by [negMargin], and do so on [streakNeed] DISTINCT embeddings in a row. Otherwise:
 *    keep searching. Ambiguity is never resolved by guessing.
 * Works with either embedding type ([ReID.isDeep] 512-d OSNet, or the 54-d colour fallback); a type change clears it.
 */
class TargetIdentity(
    private val maxGallery: Int = 10, private val maxNeg: Int = 24,
    private val streakNeed: Int = 3, private val margin: Float = 0.05f, private val negMargin: Float = 0.03f,
    private val minH: Float = 0.08f, private val minHits: Int = 2, private val addEveryMs: Long = 400,
) {
    private val gallery = ArrayList<FloatArray>()
    private val negatives = ArrayList<FloatArray>()
    private val streak = HashMap<Int, LongArray>()      // track id -> [count, last embMs counted]
    private var lastAddMs = 0L
    @Volatile var cls = -1; private set
    /** Plain-English-ish trace of the last [pick] (for the live log / tuning from real tests). */
    @Volatile var lastReport = ""; private set
    val hasIdentity: Boolean get() = synchronized(this) { gallery.isNotEmpty() }
    val gallerySize: Int get() = synchronized(this) { gallery.size }
    val negativeCount: Int get() = synchronized(this) { negatives.size }

    @Synchronized fun reset() { gallery.clear(); negatives.clear(); streak.clear(); lastAddMs = 0L; cls = -1; lastReport = "" }

    private fun best(set: List<FloatArray>, e: FloatArray): Float {
        var b = -2f
        for (g in set) if (g.size == e.size) { val s = ReID.similarity(g, e); if (s > b) b = s }
        return b
    }
    /** Similarity of [e] to the target gallery (-2 = no gallery of this embedding type). */
    @Synchronized fun score(e: FloatArray): Float = best(gallery, e)

    private fun iou(a: Det, b: Det): Float {
        val ix = (minOf(a.x2, b.x2) - maxOf(a.x1, b.x1)).coerceAtLeast(0f); val iy = (minOf(a.y2, b.y2) - maxOf(a.y1, b.y1)).coerceAtLeast(0f)
        val inter = ix * iy; val u = a.w * a.h + b.w * b.h - inter
        return if (u <= 0f) 0f else inter / u
    }

    /**
     * The target [t] is being tracked this frame. Learns its look and the looks of the bystanders in [others].
     * Returns the target's similarity to its own gallery BEFORE this update (null = no embedding yet / first look):
     * a low value while chasing means the tracker has swapped onto someone else.
     */
    @Synchronized fun observeTarget(t: Track, others: List<Track>, nowMs: Long): Float? {
        cls = t.cls
        val e = t.embedding ?: return null
        if (gallery.isNotEmpty() && gallery[0].size != e.size) { gallery.clear(); negatives.clear(); streak.clear() }   // embedding model changed
        if (gallery.isEmpty()) { gallery += e.copyOf(); lastAddMs = nowMs; t.idScore = 1f; return null }
        val s = best(gallery, e)
        t.idScore = s
        val trusted = s >= ReID.addMinFor(e)
        if (trusted && nowMs - lastAddMs >= addEveryMs && (s < 0.93f || nowMs - lastAddMs >= 3000)) {
            if (gallery.size >= maxGallery) gallery.removeAt(1)        // drop the oldest look, never the anchor
            gallery += e.copyOf(); lastAddMs = nowMs
        }
        if (trusted) for (o in others) {
            if (o.id == t.id || o.cls != t.cls || o.lostMs != 0L) continue
            val oe = o.embedding ?: continue
            if (oe.size != e.size || iou(o.box, t.box) > 0.3f) continue              // a duplicate box on the target is not a bystander
            if (best(gallery, oe) >= ReID.matchMinFor(oe) - 0.10f) continue           // looks like the target: never learn it as "not them"
            if (best(negatives, oe) >= 0.90f) continue                                // already known
            if (negatives.size >= maxNeg) negatives.removeAt(0)
            negatives += oe.copyOf()
        }
        return s
    }

    /**
     * The target is lost: is one of [cands] them? Returns the track to re-lock, or null (keep searching).
     * [excludeId] = a track id that must not be considered (-1 = none).
     */
    @Synchronized fun pick(cands: List<Track>, excludeId: Int = -1): Track? {
        if (gallery.isEmpty()) return null
        val wc = if (cls >= 0) cls else 0
        var bestT: Track? = null; var bestE: FloatArray? = null; var bs = -2f; var second = -2f
        for (c in cands) {
            if (c.id == excludeId || c.cls != wc || c.box.h < minH || c.hits < minHits) continue
            val e = c.embedding ?: continue
            if (e.size != gallery[0].size) continue
            val s = best(gallery, e)
            c.idScore = s
            if (s > bs) { second = bs; bs = s; bestT = c; bestE = e } else if (s > second) second = s
        }
        val b = bestT
        val e = if (b != null) bestE else null
        if (b == null || e == null) { streak.clear(); lastReport = "no usable candidate in view"; return null }
        val neg = best(negatives, e)
        val need = ReID.matchMinFor(e)
        val why = when {
            bs < need -> "below match ${fmt(need)}"
            bs < second + margin -> "too close to another person (${fmt(second)})"
            neg > -2f && bs < neg + negMargin -> "looks like a known bystander (${fmt(neg)})"
            else -> ""
        }
        if (why.isNotEmpty()) { streak.clear(); lastReport = "track ${b.id} score ${fmt(bs)}: $why"; return null }
        streak.keys.retainAll(setOf(b.id))
        val st = streak.getOrPut(b.id) { longArrayOf(0L, -1L) }
        if (b.embMs == 0L || b.embMs != st[1]) { st[0]++; st[1] = b.embMs }
        if (st[0] < streakNeed) { lastReport = "track ${b.id} score ${fmt(bs)}: matching ${st[0]}/$streakNeed"; return null }
        streak.clear()
        if (gallery.size >= maxGallery) gallery.removeAt(1)
        gallery += e.copyOf()
        lastReport = "track ${b.id} score ${fmt(bs)} (next person ${if (second > -2f) fmt(second) else "none"}, bystanders ${if (neg > -2f) fmt(neg) else "none"}): SAME PERSON"
        return b
    }

    private fun fmt(v: Float) = String.format(java.util.Locale.US, "%.2f", v)
}
