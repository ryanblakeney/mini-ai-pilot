package com.ryan.dronerelay

/**
 * Re-find the TAP-SELECTED person BEFORE Engage (bench finding 2026-11-13, 0.11.1: the volunteer walked out of frame and
 * back while the app was not engaged, and the selection was left on the old track id). The appearance re-lock in
 * [FollowBehavior.reLockCandidate] only runs inside Pilot.tick while ENGAGED; before Engage only the IoU tracker runs, so
 * a returning person arrives as a NEW track id. The [PerceptionEngine] refreshes ReID embeddings on every matched person
 * track regardless of engage state, so the SAME gates as [FollowBehavior.reLockCandidate] work here too: right class,
 * box.h >= 0.08, hits >= 2, similarity >= [ReID.matchMin] AND >= second-best + 0.04 (two similar people -> no guess).
 * It NEVER auto-selects a person that does not appearance-match (the class auto-pick in Pilot stays one-shot).
 * Pure Kotlin, JVM-tested ([PreEngageReFinderTest]). observe() takes the FRESH tracks this frame (what Tracker.update
 * returns) and the current pilot.targetId; non-null return = the caller should point the selection at that track id.
 */
class PreEngageReFinder {
    private var ownerId = -1                 // the track id whose identity we captured
    private var wantCls = -1
    private var wantEmb: FloatArray? = null  // frozen while the owner is lost; replaced only by adoption or a re-match

    fun observe(tracks: List<Track>, selectedId: Int): Int? {
        if (selectedId == -1) { ownerId = -1; wantCls = -1; wantEmb = null; return null }
        val sel = tracks.firstOrNull { it.id == selectedId }
        if (sel != null) {
            if (sel.id == ownerId) {
                wantCls = sel.cls
                if (sel.embedding != null) wantEmb = sel.embedding   // never wipe: a frame with no embed result keeps the last good look
            } else {
                ownerId = selectedId                                 // a fresh tap on a visible person: adopt their identity clean
                wantCls = sel.cls; wantEmb = sel.embedding
            }
            return null
        }
        if (selectedId != ownerId) { ownerId = selectedId; return null }  // a re-selection landed on a track not seen this frame: keep the frozen identity
        // ownerId == selectedId but the track is absent => the owner is lost: scan the others for an appearance match,
        // mirroring FollowBehavior.reLockCandidate exactly (best >= matchMin AND best >= second + 0.04 -> no guess).
        val we = wantEmb ?: return null
        val wc = if (wantCls >= 0) wantCls else 0
        var best: Track? = null; var bs = -2f; var second = -2f
        for (c in tracks) {
            if (c.id == selectedId) continue
            val e = c.embedding ?: continue
            if (c.cls != wc || c.box.h < 0.08f || c.hits < 2) continue
            val s = ReID.similarity(we, e)
            if (s > bs) { second = bs; bs = s; best = c } else if (s > second) second = s
        }
        if (best != null && bs >= ReID.matchMin && bs >= second + 0.04f) {
            wantEmb = best.embedding   // refresh on re-lock, like FollowBehavior does
            return best.id             // ownerId stays the lost id; next frame the caller's applied id takes the adopt branch
        }
        return null
    }
}
