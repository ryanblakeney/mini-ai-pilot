package com.ryan.dronerelay

/**
 * Re-find the TAP-SELECTED person BEFORE Engage (bench finding 2026-11-13, 0.11.1: the volunteer walked out of frame and
 * back while the app was not engaged, and the selection was left on the old track id). The appearance re-lock in
 * [FollowBehavior.reLockCandidate] only runs inside Pilot.tick while ENGAGED; before Engage only the IoU tracker runs, so
 * a returning person arrives as a NEW track id. The [PerceptionEngine] refreshes ReID embeddings on every matched person
 * track regardless of engage state, so the SAME decision as FollowBehavior ([TargetIdentity.pick]) works here too.
 * It NEVER auto-selects a person that does not appearance-match (the class auto-pick in Pilot stays one-shot).
 * Pure Kotlin, JVM-tested ([PreEngageReFinderTest]). observe() takes the FRESH tracks this frame (what Tracker.update
 * returns) and the current pilot.targetId; non-null return = the caller should point the selection at that track id.
 */
class PreEngageReFinder {
    private var ownerId = -1                 // the track id whose identity we captured
    /** Gallery + bystanders + multi-frame decision, shared logic with FollowBehavior (2026-11-13: one place decides "same person"). */
    val identity = TargetIdentity()

    fun observe(tracks: List<Track>, selectedId: Int, nowMs: Long = System.currentTimeMillis()): Int? {
        if (selectedId == -1) { ownerId = -1; identity.reset(); return null }
        val sel = tracks.firstOrNull { it.id == selectedId }
        if (sel != null) {
            if (sel.id != ownerId) { ownerId = selectedId; identity.reset() }   // a fresh tap on a visible person: adopt their identity clean
            identity.observeTarget(sel, tracks, nowMs)
            return null
        }
        if (selectedId != ownerId) { ownerId = selectedId; return null }  // a re-selection landed on a track not seen this frame: keep the frozen identity
        // the owner is lost: appearance decision over everyone else in view (never a guess)
        val hit = identity.pick(tracks, excludeId = selectedId) ?: return null
        ownerId = hit.id                     // the caller applies this id; the gallery carries over
        return hit.id
    }
}
