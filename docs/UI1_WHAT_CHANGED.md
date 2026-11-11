# What changed in 0.7.0 — the new DJI Fly-style screen

**In one line:** the app now looks like DJI Fly — the camera picture fills the whole screen and the
controls float on top of it — instead of a scrollable list of buttons under a small video box.

## The new layout (default)

- **Full-screen video.** The camera feed fills the entire display. Nothing scrolls. Landscape-locked,
  system bars hidden (swipe from an edge to get them back for a moment).
- **Top status bar.** Connection status on the left; battery, GPS satellites, video signal, the red
  recording dot and the app version on the right. The ⚙ gear button lives here.
- **Bottom-left telemetry strip.** `H` height, `D` distance to home, `H.S.` horizontal speed,
  `V.S.` vertical speed — the same four numbers DJI Fly shows.
- **Left round buttons (flying):** Take off, Land, Return home, ENGAGE. Big round translucent
  buttons, one tap each, confirmations unchanged.
- **Right round buttons (camera / vision):** Record, Track, Follow, Look around. Follow opens a
  small pop-out to pick **Person / Bike / Car**.
- **STOP.** Big red, always visible, bottom-centre, never inside a menu. Same job as before.
- **Settings panel.** The gear button slides a panel in from the right: follow distance ±, fence ±,
  Calibrate range, Aircraft / Simulator connect (with the sim laptop-IP box), avoid/boxes toggles,
  the diagnostics line, the telemetry dump, the log, and **legacy layout** (see below). Tap the
  video to pick a target closes the panel on its own.
- Tap-to-pick a target on the video works exactly as it did before.

## What did NOT change

Nothing about how the aircraft is controlled. Every safety path is untouched: STOP on screen and on
**either volume key**, the remote-stick override, auto-stop when the app leaves the screen or loses
telemetry, the ENGAGE confirmation, the recorder, and the PC link. The follow logic, Re-ID, the
look-around scan and all the tracker/behaviour code are byte-for-byte the same — this release is
screen furniture only.

## How to get the old screen back

Tap the **gear** → **legacy layout**. The old scrollable screen is still fully supported and is
remembered as your choice. There is deliberately no button back (one-way escape hatch) — if you
later want the new HUD again, say the word and I'll add a "new layout" button (or clear the
`layout` setting in app data).

## Evidence the layout works

`HudRenderTest` (Robolectric) lays the HUD out at both Fold-7 screen sizes (cover 954×415, inner
1020×394 dp) and checks every control is on-screen, at least 48 dp, and that STOP never sits under
the buttons, telemetry, top bar or the open settings panel. Screenshots of all four states are in
`docs/screenshots/` (cover, inner, panel open, follow pop-out).

## Known weak spots (your call on the phone)

- Buttons say their job in small text inside the circle; DJI Fly uses pictograms instead. If the
  labels read too small in sunlight (especially "Return home" / "Look around"), say so and the next
  pass swaps them for icons.
- The settings panel slides over the right button column — intended; STOP stays clear.

## Before any flight

This is a **props-off, on-phone check first**: put it in front of you with props OFF and confirm the
buttons do what you expect on your actual Fold. **It needs your on-phone OK (props off) before any
flight** — the layout changed, the drone didn't, but I want your eyes on it.
