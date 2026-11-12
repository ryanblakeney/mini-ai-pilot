# FC-sim bench runbook (DEV — props OFF, Ryan present)

DJI's flight-controller-internal simulator (`FlightController.getSimulator()`, MSDK v4) lets the
full virtual-stick path — engage, safety, pilot loop, PC link — run against the real FC with the
props OFF. This build **refuses virtual-stick commands on the real aircraft unless the FC sim is
confirmed running** (SimGate, fail closed): ENGAGE works, but every `sendVel`/`sendGroundVel`
returns false until START confirms, so the pilot loop self-stops with "link refused command".

## Setup
1. **Props OFF.** Battery installed, aircraft on the bench, Ryan present the whole session.
2. APK `0.6.2-dev` (identifiable in the status line). Tap **Aircraft** as usual and wait for
   "aircraft connected".
3. **Long-press the "Aircraft" button** → dialog *"DEV — FC simulator (props-off bench only)"*.
   Home lat/lon prefills from the aircraft's home/current fix, else from the last values used
   (prefs `simHomeLat`/`simHomeLon`). They must be non-zero and valid.

## Session
1. **Start FC sim** → expect `fc-sim START ok in N ms (home lat lon)` (or a harmless error
   callback if this aircraft/firmware refuses the sim — the gate simply stays closed and nothing
   else changes). The status line then shows **FC-SIM ON**.
2. ENGAGE and drive small setpoints (Hold / follow at low gain). Sticks move the FC's internal
   model; real motors never spin. If the sim stops mid-session, the pilot self-stops on the
   refused command — that is the fail-safe working.
3. **Stop FC sim** (long-press → Stop FC sim) at the end: the gate closes on every stop outcome.

## After the session
- **Power-cycle the aircraft after benching.** Sim mode can persist over `stop()` quirks; the
  power-cycle guarantees the next real flight starts clean.
- Recorder JSONL lines `{"k":"sim", ...}` carry `kind` (`start`/`start-fail`/`stop`) and
  `latencyMs` of the SDK callback — feed these into the plant model for sim-to-real work.

## Safety model (what is enforced in code)
- `SimGate.permitStick(simConfirmed, controlOn)` — both must be true; never true by default.
- `startSim` confirms ONLY in the SDK success callback; a throw or error callback leaves the gate closed.
- `stopSim` closes the gate on ANY result. Refusal log is edge-triggered (once per state change).
- Takeoff/land/RTH/enable/disable logic and the AirSim `SimLink` bridge are untouched.
