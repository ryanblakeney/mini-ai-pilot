# BENCH_LLM0 — "Ask the drone (beta)" 5-minute props-off bench

Goal: measure on-device Gemma VLM latency / heat / battery impact and answer quality,
with and without the depth model competing for cores. **Props OFF. Drone can be powered.**

## Setup (once per session)

1. Phone (Z Fold 7) and sable on the same Wi-Fi. Drone powered, **props OFF**.
2. Make sure the lab mirror is up on sable:
   `systemd-run --user --collect --unit=llm-mirror python3 ~/projects/dji-relay/tools/lab_server.py ~/llm-models/llm0 8234`
   Check: `curl -s http://100.115.127.16:8234/ | head` lists the `.litertlm` files.
3. Install the 0.16.1-llm0 APK. On the phone: open the app → **Settings panel (gear)** →
   tap **"Ask the drone: off"** so it reads **"Ask the drone: ON"**. An **Ask** tile now sits in the bottom dock.
4. Tap the **Ask** tile. If no model is on the phone yet: keep the base URL
   `http://100.115.127.16:8234/`, tap **Download** on **Gemma 4 E2B (~2.4 GB)** and wait
   (wired-speed Wi-Fi: a couple of minutes). It checksum-verifies against the pinned sha256.
   Later you can repeat the bench with Gemma 3n E2B the same way (lab mirror only — license-gated).
5. Units on screen stay **feet / mph** — if you ever see metres, that is a bug.

## The run — 10 questions × 2 passes

Aim the camera at the scene in front of the drone. For **each** of the 10 questions below,
ask it **twice**:

- **Pass A (depth ON)** — default: perception running as usual (depth model active).
- **Pass B (depth paused)** — phone hot path: let the phone get warm (thermal status ≥ moderate)
  so the app auto-pauses depth for the query, **or** simply run with **Engage off** / depth off
  in Settings. The metrics line records what actually happened (`depthOn`, `depthPausedForLlm`).

Ask bar: type (or Mic) → **Ask**. Wait for the answer before the next question (one query at a time).

The 10 fixed questions (from `LlmBench.QUESTIONS` in `AskDrone.kt`):

1. what is directly ahead?
2. is there a tree within 20 ft?
3. describe obstacles on the left and right
4. is there a person?
5. what is on the ground in front of me?
6. is there a fence in view?
7. is the path straight ahead clear or blocked?
8. what is the closest object and roughly how far (feet)?
9. is there a building or house visible?
10. list everything you can see.

**Accuracy note per answer (honest):** next to each question mark **correct / wrong / partial**
vs what the camera actually shows. No benefit of the doubt — "partial" if it hand-waves.
Distance answers: note the claimed feet vs your estimate.

## Reading the results

On sable, while you bench:

```
tail -f ~/dji-relay-logs/app.log | grep '"e":"llm"'
```

One JSON line per query:

| field | meaning |
|---|---|
| `model` | `gemma-4-e2b` / `gemma-3n-e2b` |
| `backend` | `cpu` or `gpu` (GPU is tried first only if you tapped the Backend button before load) |
| `frame` | `jpeg` = camera frame was attached; `none` = text-only (no video) |
| `ttftMs` | time to first token — cold this includes model load + image prefill |
| `prefillMs` | currently equals ttftMs (prompt+image prefill dominates it) |
| `totalMs` | question → last token |
| `tokensOut` / `charsOut` | answer size; question 10 should be the biggest |
| `decodeTokPerS` | tokens/s over the decode window `(totalMs-ttftMs)` — the headline number |
| `thermalBefore/After` | `PowerManager.currentThermalStatus`: -1 unknown, 0 none, 1 light, 2 moderate, 3 severe, ≥4 critical |
| `battBefore/After` | battery % before/after the query (drop per query) |
| `depthOn` | depth inference was active when you hit Ask |
| `depthPausedForLlm` | app paused depth for this query (thermal ≥ moderate) — Pass B should mostly show true-with-paused |

Compare Pass A vs Pass B on `decodeTokPerS`, `ttftMs` and the thermal delta. Expected: Pass B
faster decode, smaller thermal climb. Also glance at **HudRenderTest-style sanity**: the Ask tile
is bottom-dock only and nothing on the Ask page can command the aircraft — if anything ever moves
the drone from this screen, stop and file a bug immediately.

## Repeat for the second model (optional, same day)

Download **Gemma 3n E2B (3.4 GB, mirror only)**, flip nothing else, rerun the 20 queries.
Compare `decodeTokPerS` and answer correctness between the two models in your notes.
