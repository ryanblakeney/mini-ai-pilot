# First-flight field checklist — Drone Relay (one page, props OFF unless stated)

Ground each hardware unknown with a MEASURED value before the first tape. Fly nothing new on this list — this is verification, staged the way the K-18 handoff demands.

## A. Bench setup (props OFF, Ryan at the remote) — ~3 min
1. [ ] Props OFF, aircraft on the bench, battery in, remote on, phone connected → log shows `aircraft connected`.
2. [ ] Settings → **FC simulator (props-off bench)** → wait for `fc-sim START ok` in the log. Engage is REFUSED without it (FC sim cannot start once flying). Status line shows `FC-SIM ON`.
3. [ ] ENGAGE (hover). Record: tap Record (or it auto-starts on first flying sample).

## B. Gimbal pitch read-back (K-18 open item: does the shipped Mini obey the SDK gimbal write at all?)
Command a gimbal target (Look / v2 gimbal law). Then read back — commanded ≠ confirmed until proven:
- [ ] In the log/flight file, telemetry `"gimbal"` field reaches the commanded pitch within **±3° in ~2 s** and holds.
- [ ] NOT a stale value: repeated commands issued while `"gimbal"` never moves = the Mini ignores SDK gimbal writes → record FAIL, fly with gimbal treated as FIXED in the planner.
- [ ] `"gimbal": null` forever = no read-back at all → same verdict as above.

## C. Depth pitch sign (K-18 #6: derived from cam_to_body convention, never verified on-device)
Put a real tall object (standing person or backpack against the wall) dead ahead at a **measured 2 m**, gimbal near the working angle, pipeline running (ENGAGED in a mode that runs the v2 pipeline).
- [ ] Log line `v2 pipeline: occ pts N …` shows **N > 0** with the object in view.
- [ ] The object's point in the `v3d` lines / occ print lands **AHEAD** (positive forward) at ≈2 m and **BELOW** camera height. Points behind or above = sign flipped → FAIL, stop_v untrusted.

## D. Metric scale wall-check (K-18 #2: depth is relative-disparity, linearly remapped to [0.3, 6] m — scale is an assumption)
Tape-measure two true distances on the floor (nose at tape mark): **wall/person at 2.00 m and at 4.00 m**.
- [ ] Reading error ≤ **0.5 m** at both distances.
- [ ] Order preserved: the 4 m reading is larger than the 2 m reading.
- [ ] Write the two measured errors into the flight notes. Wrong scale makes the stop-shield bite too early/late — **do not trust stop distances in flight until this passes.** (Do not measure off bare gravel floor — textureless surfaces read wrong.)

## E. Props-off kill re-verify (compressed; ENGAGED on FC-sim) — every line must fire BEFORE any flight
| Trigger | Action | Expected (log + flight `e` line) |
|---|---|---|
| RC grab | Push any stick past 0.10 | stop reason `kill-switch: rc stick …` and pilot drops to MANUAL; sticks have authority |
| Camera dead | Cover the lens | `kill-switch: vision frame … ms stale (>300)` |
| STOP button | Press dock STOP, then notification STOP separately | `stop: STOP pressed` / `stop: STOP (notification)` |
| Battery ≤ 15 % | Not benchable | JVM boundary-proven only; watch live on first flight |
After benching: **power-cycle the aircraft** (FC-sim state can persist over stop() quirks).

## F. Per-flight recording proof (after landing, from the lab laptop)
1. [ ] Today's file arrived: `ls -t ~/dji-relay-logs/flights | head`.
2. [ ] `python3 ~/projects/dji-relay/tools/validate_flight.py <file>` → **PASS** and `closed cleanly (rec_stop marker)`.
3. [ ] `no rec_stop marker` warning = the app died mid-record. The boot recovery sweep re-uploads the orphan on next app launch (log: `re-uploaded N flight file(s)`); check it shows up on the server afterwards.

**Sign-off rule:** B, C, D each get a PASS/FAIL + the measured number in the flight notes. A FAIL on C or D means no autonomous follow before it is fixed.
