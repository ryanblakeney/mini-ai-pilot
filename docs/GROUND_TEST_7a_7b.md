# Ground-test plan — 7a re-find + 7b look-around (Drone Relay 0.11.1)

Built 2026-11-13 from `ui-controller-safe` (0.11.1: re-find the tap-selected person **before Engage** — the appearance re-lock that used to run only inside the pilot loop while engaged now also runs pre-engage, same gates: appearance match only, never a guess; earlier fixes kept: tap-retarget identity reset, velocity-first exitSide, ReID global-mean fix, matchMin 0.63 / swapBelow 0.46). APK: `~/projects/dji-relay/apks/DroneRelay-0.11.1.apk` on sable, install on the Fold 7.
Everything here is **props OFF** unless a stage says otherwise. Search and scan modes are **yaw-only by design** — the app never translates in these modes until Ryan explicitly OKs a later stage.

## What was already proven offline (no aircraft needed)
- 154 JVM unit tests green: re-ID separation, tracker 25 s lost-track memory + exit side, search sweep phases (hold → exit-side turn → 360° scan → give up), re-lock on appearance match only, **pre-engage re-find (found-once-then-adopted, no guess between look-alikes, wrong person never selected)**, wrong-person swap alarm, roster merge/bearing/expiry logic.
- Re-ID threshold on 33 free-licensed person photos (private set, never committed): centred-cosine same-person P05 = 0.662 vs different-person P95 = 0.581 → `matchMin = 0.63`. Measured on this (pessimistic) set: ~3% of strangers would clear the threshold, ~4% of true re-encounters fall below (missed, then it searches/gives up — the safe direction). A guaranteed no-wrong-lock needs the ONNX re-ID model (follow-up card), so **the checklist below explicitly checks for wrong-person re-locks**.

## Stage 0 — bench, props OFF, no engagement (~10 min)
1. Props OFF, aircraft on the bench, remote on, phone connected, app 0.11.1.
2. Follow person → tap the volunteer's box. Expect: red/selected box, log `target: person #N`.
3. Volunteer walks out of frame for 3 s and returns **while NOT engaged**. Expect: log `re-found the same person before engage (track N)` and the RED selection moves onto the new box (new in 0.11.1). If they come straight back the tracker may simply keep the same track id — that also passes.
4. Have a second person stand in first while the volunteer is out of frame, then volunteer returns: the app must NOT give the selection to the replacement — only an appearance match re-selects (class auto-pick is one-shot). Wrong-person re-selection here is a FAIL.

## Stage 1 — bench, props OFF, engaged (~10 min)
Ryan holds the remote the whole time; STOP / volume key ends any stage instantly.
0. BEFORE Engage: open Settings → "FC simulator (props-off bench)" and wait for `fc-sim START ok` in the log — Engage on the real aircraft is refused without it (the FC sim can't be started in flight).
1. ENGAGE (hover) while on the bench, props OFF. Virtual stick is live but the aircraft is on the ground and not flying; the status line's `cmd yaw` is the observable.
2. Follow the volunteer, then have them leave frame. Expect in the status/log: hold ~1.2 s, then `cmd yaw` ≈ +15 (or −15) toward the exit side (EXIT), continuous yaw during the sweep (SCAN), and after ~30 s: `target lost too long -> hover`.
3. Volunteer re-enters frame during the sweep: expect log `re-locked onto the same person (track N)` and the sweep stops. **Check the box is really the same person.** Then repeat with the LOOK-ALIKE standing in and confirm re-lock does NOT fire on the wrong person (it should keep searching or give up).
4. Look around: press the button. Expect: yaw sweep at 15 °/s in place, `here: 0NN° X.Xm ...` lines + radar dots appearing, log `scan: person ...`. Tap one roster person when it is boxed → mode FOLLOW on that person.
5. Fence buttons: −5/+5 changes `Fence: NN m`; outside the fence only affects translation (both new modes are yaw-only, so this is a UI/state check here).

## Stage 2 — with props, controlled hover, Ryan's per-stage OK (NOT scheduled here)
Only after Stages 0–1 pass and Ryan gives a fresh OK, props on, open area, Ryan at the sticks (stick movement instantly reclaims the aircraft):
1. Hover 2–3 m, follow at 15 ft, volunteer walks out of frame → confirm the drone turns the right way and re-locks on the SAME person; battery and geofence behave.
2. Repeat 5 times → record re-find count / wrong-lock count (target: ≥4/5 re-find with the same person, 0/5 wrong locks; report honestly).
3. Look-around hover with 2–3 people around → roster count matches reality roughly, bearings within ±15°, ranges ±30%.
4. Re-run `REID_DATA`-style threshold check on any recorded failures; a wrong lock or missed re-lock at this stage is the trigger to prioritize the ONNX re-ID card.

## Notes for the log
- Every flight auto-records (JSONL to the tailnet sink); re-lock events appear as `{"k":"e","e":"relock"}` and scan discoveries as `e:"scan"`. Count them in the sink file afterwards.
- No footage or GPS is published; the Commons eval set stays in `~/datasets/reid-smoke` on sable (private).
